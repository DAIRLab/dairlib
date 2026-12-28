"""Give one run its own simulator parameters (run_sim_headless.sh --sim-param).

Usage: sim_param_override.py <resource root> <new root> "key: value" ...

<new root> mirrors the simulator's resource root (symlinks) with a real copy of
its parameter folder.  Each "key: value" replaces that top-level key in
elastoplastic_sim_params.yaml or mpm_params.yaml, whichever has it.  The key
tool_radius [m] is not a yaml key: it sets the radius of the spherical tip in the
run's copy of end_effector_full.urdf (T-073).  tool_roller "<radius> <length> <yaw>"
[m, m, rad] replaces that sphere by a horizontal roller with round ends (T-090);
the tip's frame stays parallel to the world frame.
"""
import math
import os.path as op
import re
import sys

sys.path.insert(0, op.dirname(op.abspath(__file__)))
from snapshot_sweep import SIM_PARAMS_REL, mirror  # noqa: E402

MODELS_REL = "drake/examples/multibody/deformable/models"
FILES = ["elastoplastic_sim_params.yaml", "mpm_params.yaml"]


def main(src, dst, overrides):
    tool = [o for o in overrides if o.startswith(("tool_radius:", "tool_roller:"))]
    mirror(src, dst, [SIM_PARAMS_REL] + ([MODELS_REL] if tool else []))
    for o in overrides:
        key = o.split(":")[0].strip()
        if key == "tool_roller":
            f = op.join(dst, MODELS_REL, "end_effector_full.urdf")
            radius, length, yaw = [float(v) for v in o.split(":")[1].split()]
            text, n = re.subn(
                r'<origin rpy="0 0 0" xyz="0 0 0.0"/>\s*<geometry>\s*'
                r'<sphere radius="0.0195"/>',
                f'<origin rpy="0 {math.pi / 2} {yaw}" xyz="0 0 0.0"/>\n'
                f'      <geometry>\n        <drake:capsule radius="{radius}" '
                f'length="{length}"/>', open(f).read())
            if n != 2:
                sys.exit(f"sim_param_override: {n} spheres in {f}, not 2")
            open(f, "w").write(text)
            continue
        if key == "tool_radius":
            f = op.join(dst, MODELS_REL, "end_effector_full.urdf")
            text, n = re.subn(r'<sphere radius="0.0195"/>',
                              f'<sphere radius="{float(o.split(":")[1])}"/>',
                              open(f).read())
            if n != 2:
                sys.exit(f"sim_param_override: {n} spheres in {f}, not 2")
            open(f, "w").write(text)
            continue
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
