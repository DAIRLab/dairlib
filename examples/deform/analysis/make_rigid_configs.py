#!/usr/bin/env python3
"""T-109: parameter sets whose 8 support nodes are one rigid body (rigid_support).

Usage: make_rigid_configs.py <set> ... [--suffix _rigid] [--force-scale 1.0]
Writes <set><suffix>: only the 4 joints of the 9th node are left, so the weights of
the internal contacts keep their last 4 (slack) or 8 (slide) entries, and C3 uses
the exact Riccati QP and an LCS without automatic differentiation (both exact).
Nothing else changes.
"""
import argparse
import os.path as op
import re
import shutil

import yaml

from sc3_offline import set_opt

ROOT = op.join(op.dirname(op.abspath(__file__)), "../parameters")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sets", nargs="+")
    ap.add_argument("--suffix", default="_rigid")
    ap.add_argument("--force-scale", type=float)
    a = ap.parse_args()
    for src in a.sets:
        dst = src + a.suffix
        shutil.copytree(op.join(ROOT, src), op.join(ROOT, dst), dirs_exist_ok=True)
        f = op.join(ROOT, dst, "deform_controller_params.yaml")
        text = open(f).read().replace(f"parameters/{src}/", f"parameters/{dst}/")
        open(f, "w").write(text)

        f = op.join(ROOT, dst, "elastoplastic_sc3_options.yaml")
        text = open(f).read()
        options = yaml.safe_load(text)
        for key, value in options.items():
            m = re.fullmatch(r"[gu]_(eta_)?internal_(slack|sigma)", key)
            if m:
                keep = value[-4 if m[2] == "slack" else -8:]
                assert len(value) in (22, 44)
                text = set_opt(text, f"{key}: {keep}")
        text = set_opt(text, "c3_riccati_qp: true")
        text = set_opt(text, "constant_smooth_dynamics: true")   # same LCS, sooner
        assert yaml.safe_load(text).keys() == options.keys() | {"c3_riccati_qp", "constant_smooth_dynamics"}
        open(f, "w").write(text)

        f = op.join(ROOT, dst, "reduced_model_params.yaml")
        text = set_opt(open(f).read(), "rigid_support: true   # T-109")
        if a.force_scale:
            text = set_opt(text, f"rigid_support_force_scale: {a.force_scale}")
        open(f, "w").write(text)
        print(dst)


if __name__ == "__main__":
    main()
