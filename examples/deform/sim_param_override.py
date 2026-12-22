"""Give one run its own simulator parameters (run_sim_headless.sh --sim-param).

Usage: sim_param_override.py <resource root> <new root> "key: value" ...

<new root> mirrors the simulator's resource root (symlinks) with a real copy of
its parameter folder.  Each "key: value" replaces that top-level key in
elastoplastic_sim_params.yaml or mpm_params.yaml, whichever has it.
"""
import os.path as op
import re
import sys

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from snapshot_sweep import SIM_PARAMS_REL, mirror  # noqa: E402

FILES = ["elastoplastic_sim_params.yaml", "mpm_params.yaml"]


def main(src, dst, overrides):
    mirror(src, dst, [SIM_PARAMS_REL])
    for o in overrides:
        key = o.split(":")[0].strip()
        hits = 0
        for name in FILES:
            f = op.join(dst, SIM_PARAMS_REL, name)
            text, n = re.subn(rf"(?m)^{re.escape(key)}:.*$", lambda _: o,
                              open(f).read())
            if n:
                open(f, "w").write(text)
            hits += n
        if hits != 1:
            sys.exit(f"sim_param_override: {key} found {hits} times in {FILES}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], sys.argv[3:])
