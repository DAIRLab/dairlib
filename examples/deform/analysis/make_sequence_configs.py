#!/usr/bin/env python3
"""T-092: parameter sets for one piece of dough that is shaped into several
targets in a row, without a reset.

Writes parameters/seq<name>_<suffix> for the sequences below and both planners:
a copy of the set of the first target, whose goal_params.yaml also lists the
later targets (goal_sequence).  The sets of the four targets differ only in the
target, so nothing else changes at a switch.  Score with score_sequence.py.

Usage: make_sequence_configs.py [--seconds 60]
"""
import argparse
import os.path as op
import re
import subprocess
import sys

import yaml

HERE = op.dirname(op.abspath(__file__))
PARAMS = op.join(HERE, "..", "parameters")
# Every target once from the block or from another shape; in both sequences a
# carved shape must be flattened again.
SEQUENCES = {
    "A": ["flat75x3", "groove_x3", "cross_y3", "flat75x3"],
    "B": ["bowl_xy25", "flat75x3", "cross_y3", "groove_x3"],
}
SUFFIXES = ["surf22_noc3_12_c3only3c_s6u10", "surf22_noc3_12"]  # SC3, S2


def load(config, name):
    with open(op.join(PARAMS, config, name)) as f:
        return yaml.safe_load(f)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seconds", type=float, default=60, help="per target")
    a = ap.parse_args()
    for name, targets in SEQUENCES.items():
        for suffix in SUFFIXES:
            src, dst = f"{targets[0]}_{suffix}", f"seq{name}_{suffix}"
            options = [load(f"{t}_{suffix}", "elastoplastic_sc3_options.yaml")
                       for t in targets]
            meshes = [o.pop("target_mesh_file") for o in options]
            if any(o != options[0] for o in options):
                sys.exit(f"{suffix}: the targets' options differ in more than "
                         "the mesh")
            subprocess.run([sys.executable, op.join(HERE, "make_config.py"),
                            src, dst], check=True)
            phases = []
            for k in range(1, len(targets)):
                nodes = load(f"{targets[k]}_{suffix}", "goal_params.yaml")[
                    "fixed_node_targets_vector"]
                phases.append(
                    f"  - start_time: {k * a.seconds}\n"
                    f"    target_mesh_file: {meshes[k]}\n"
                    f"    node_targets: {nodes}\n")
            path = op.join(PARAMS, dst, "goal_params.yaml")
            with open(path) as f:
                text = re.sub(r"\n# T-092:.*", "\n", f.read(), flags=re.S)
            with open(path, "w") as f:
                f.write(text.rstrip("\n") + "\n\n# T-092: the targets after the "
                        "first one (make_sequence_configs.py).\ngoal_sequence:\n"
                        + "".join(phases))
            print(dst, " -> ".join(targets))


if __name__ == "__main__":
    main()
