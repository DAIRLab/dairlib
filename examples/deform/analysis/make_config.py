#!/usr/bin/env python3
"""Clone a parameter set under examples/deform/parameters (T-042).

Usage: make_config.py <src> <dst> [--mesh targets/<x>.obj [--inset 0.003]]
           [--opt "key: value"]... [--model-opt "key: value"]...
Copies parameters/<src> to parameters/<dst> (which may be the same), repoints the yaml paths, sets
target_mesh_file and the 8 node targets (the mesh's bounding box, inset like
flat75: 3 mm in xy, node bottom 4 mm above the table), and appends or
replaces each --opt line in elastoplastic_sc3_options.yaml and each --model-opt
line in reduced_model_params.yaml.
"""
import argparse
import os.path as op
import re
import shutil
import sys

import yaml

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import shape_distance as sd  # noqa: E402
from sc3_offline import set_opt  # noqa: E402
from target_meshes import DIRECTIONS  # noqa: E402

ROOT = op.join(op.dirname(op.abspath(__file__)), "../parameters")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--mesh")
    ap.add_argument("--inset", type=float, default=0.003)
    ap.add_argument("--opt", action="append", default=[])
    ap.add_argument("--model-opt", action="append", default=[])
    a = ap.parse_args()
    dst = op.join(ROOT, a.dst)
    if a.src != a.dst:
        shutil.copytree(op.join(ROOT, a.src), dst, dirs_exist_ok=True)
    f = op.join(dst, "deform_controller_params.yaml")
    s = open(f).read().replace(f"parameters/{a.src}/", f"parameters/{a.dst}/")
    open(f, "w").write(s)
    opts = list(a.opt)
    if a.mesh:
        opts.append(f"target_mesh_file: examples/deform/{a.mesh}")
        t = sd.load_obj(op.join(ROOT, "..", a.mesh)).reshape(-1, 3)
        lo, hi = t.min(0), t.max(0)
        lo, hi = lo + [a.inset, a.inset, 0.004], hi - [a.inset, a.inset, 0]
        nodes = (lo + hi) / 2 + DIRECTIONS * (hi - lo) / 2
        text = "fixed_node_targets_vector: [" + (",\n" + " " * 28).join(
            "[" + ", ".join(f"{c:.4f}" for c in n) + "]" for n in nodes) + "]"
        f = op.join(dst, "goal_params.yaml")
        s, n = re.subn(r"(?m)^fixed_node_targets_vector: \[\[.*?\]\]", text,
                       open(f).read(), flags=re.S)
        assert n == 1, n
        open(f, "w").write(s)
    for name, lines in (("elastoplastic_sc3_options.yaml", opts),
                        ("reduced_model_params.yaml", a.model_opt)):
        f = op.join(dst, name)
        s = open(f).read().rstrip("\n") + "\n"
        for o in lines:
            s = set_opt(s, o)
        data = yaml.safe_load(s)  # fail here, not when the controller starts
        for o in lines:
            assert data[o.split(":")[0]] == yaml.safe_load(o)[o.split(":")[0]], o
        open(f, "w").write(s)
    print(op.normpath(dst))


if __name__ == "__main__":
    main()
