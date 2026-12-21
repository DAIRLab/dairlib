"""Freeze the controller and simulator binaries and parameters for a sweep.

Usage:  python3 examples/deform/snapshot_sweep.py [--root <dir>] [--label <s>]

Creates <root>/<YYMMDD_HHMMSS>[_<label>]/ (root default
/home/bibit/logs/snapshots) and prints its dairlib/ directory on the last line.
Run the sweep from the snapshot's copy of the scripts:

    SNAP=$(python3 examples/deform/snapshot_sweep.py --label e018 | tail -n 1)
    $SNAP/examples/deform/run_sweep.sh -j 1 -s "20 21" -- 600 --lockstep 0.25 \
        --sim-end 80 --c3-params examples/deform/parameters/shape_cost/deform_controller_params.yaml

Both runner scripts locate dairlib from their own path, so they then work in
the snapshot: the controllers run from copies of their binaries, read copies
of every parameter yaml (relative paths resolve against the snapshot), and
the simulator runs from a copy of its binary and its bazel shared libraries
and reads copies of its parameter yamls (DRAKE_RESOURCE_ROOT).  So you can
edit yamls and scripts and rebuild either repo while the sweep runs.

Layout:  <snap>/dairlib/ mirrors ~/dairlib: copied paths are listed in
DAIRLIB_COPY; every other entry is a symlink to the live tree (models, meshes,
runfiles, which a rebuild does not change in practice).  <snap>/sim/ holds
the simulator binary, lib/ (its _solib_k8 libraries, libdrake.so included,
since rebuilding elastoplastic_drake rewrites them) and res/, a mirror of its
runfiles with the parameter folder copied.  <snap>/dairlib/snapshot_env.sh
tells run_sim_headless.sh to use them; <snap>/dairlib/snapshot_git_state.txt
(the three repos' HEAD and diff at snapshot time) replaces the live git state
in each run's git_state.txt.

dairlib's own binaries still link libdrake.so from the bazel cache; that only
changes if dairlib's drake dependency changes.  Snapshots live under
/home/bibit/logs, so they may be deleted once their sweep has ended.
"""

import argparse
import glob
import os
import os.path as op
import shutil
import subprocess
import sys
from datetime import datetime

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from start_logging import DAIR_PATH, OTHER_REPOS, git_state  # noqa: E402

SIM_REPO = OTHER_REPOS["elastoplastic_drake"]
SIM_BIN_REL = "bazel-bin/examples/multibody/deformable/elastoplastic"
SIM_PARAMS_REL = "drake/examples/multibody/deformable/parameters"

# Relative to dairlib; globs allowed.
DAIRLIB_COPY = [
    "examples/deform/parameters",
    "examples/deform/analysis",
    "examples/deform/*.sh",
    "examples/deform/*.py",
    "examples/sampling_c3/shared_parameters",
    "common/parameters",
    "bazel-bin/examples/deform/franka_deform_controller",
    # c3's solver yamls are read during solves; the live runfiles link into
    # the bazel cache's external/c3+, which a c3 re-pin re-fetches (E-037
    # seed 29 died on a missing solver_options_default.yaml, Dec 21).
    "bazel-bin/examples/deform/franka_deform_controller.runfiles/c3+",
    "bazel-bin/examples/deform/franka_osc_controller",
    "bazel-bin/examples/deform/franka_visualizer",
]


def mirror(src, dst, copy_rel):
    """Makes dst a mirror of directory src: each path in copy_rel (relative
    to src) is copied with symlinks followed; every other entry is a symlink
    to its real path.  Directories on the way to a copied path are real."""
    copy_rel = [op.normpath(p) for p in copy_rel]
    os.makedirs(dst, exist_ok=True)
    for name in sorted(os.listdir(src)):
        s, d = op.join(src, name), op.join(dst, name)
        if name in copy_rel:
            if op.isdir(s):
                shutil.copytree(s, d, symlinks=False,
                                ignore=shutil.ignore_patterns("__pycache__"))
            else:
                shutil.copy2(s, d, follow_symlinks=True)
            continue
        below = [p[len(name) + 1:] for p in copy_rel
                 if p.startswith(name + os.sep)]
        if below:
            mirror(op.realpath(s), d, below)
        else:
            os.symlink(op.realpath(s), d)


def bazel_libs(binary):
    """(soname, real path) of each shared library `binary` loads from a
    bazel _solib_k8 tree."""
    out = subprocess.check_output(["ldd", binary]).decode()
    libs = []
    for line in out.splitlines():
        parts = line.split("=>")
        if len(parts) == 2 and "_solib_" in parts[1]:
            libs.append((parts[0].strip(),
                         op.realpath(parts[1].split("(")[0].strip())))
    return libs


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default="/home/bibit/logs/snapshots")
    parser.add_argument("--label", default="")
    args = parser.parse_args()

    stamp = datetime.now().strftime("%y%m%d_%H%M%S")
    snap = op.join(args.root, stamp + (f"_{args.label}" if args.label else ""))
    os.makedirs(snap)

    # 1. dairlib.
    copy_rel = []
    for pattern in DAIRLIB_COPY:
        matches = glob.glob(op.join(DAIR_PATH, pattern))
        if not matches:
            sys.exit(f"snapshot_sweep: nothing matches {pattern}")
        copy_rel += [op.relpath(m, DAIR_PATH) for m in matches]
    dair = op.join(snap, "dairlib")
    mirror(DAIR_PATH, dair, copy_rel)

    # 2. Simulator: binary, its bazel shared libraries, its resources.
    sim_bin = op.realpath(op.join(SIM_REPO, SIM_BIN_REL))
    simdir = op.join(snap, "sim")
    os.makedirs(op.join(simdir, "lib"))
    shutil.copy2(sim_bin, op.join(simdir, "elastoplastic"))
    for soname, lib in bazel_libs(sim_bin):
        shutil.copy2(lib, op.join(simdir, "lib", soname))
    mirror(sim_bin + ".runfiles", op.join(simdir, "res"), [SIM_PARAMS_REL])

    # 3. Code state and the runner's hook.
    with open(op.join(dair, "snapshot_git_state.txt"), "w") as f:
        f.write(f"frozen by snapshot_sweep.py at {stamp} into {snap}\n\n")
        f.write(f"=== dairlib ({DAIR_PATH})\n{git_state(DAIR_PATH)}\n\n")
        for name, path in OTHER_REPOS.items():
            f.write(f"=== {name} ({path})\n{git_state(path)}\n\n")
    with open(op.join(dair, "snapshot_env.sh"), "w") as f:
        f.write("# Sourced by run_sim_headless.sh (written by snapshot_sweep.py)\n"
                f"SNAPSHOT={snap}\n"
                f"SIMBIN={simdir}/elastoplastic\n"
                f"SIM_LIB={simdir}/lib\n"
                f"SIM_RESOURCE_ROOT={simdir}/res\n"
                f"SIM_PARAMS_DIR={simdir}/res/{SIM_PARAMS_REL}\n")
    print(f"snapshot: {snap}", file=sys.stderr)
    print(dair)


if __name__ == "__main__":
    main()
