#!/usr/bin/env python3
"""Top-surface height error between the dough and a target (T-043).

The two-sided surface RMS (shape_distance.py) barely sees a carved feature:
a flat block of the right footprint and volume already closes about 75% of
the gap to targets/groove_d20.obj.  This metric compares height maps:

  H   RMS over the target's footprint (2.5 mm grid) of
      h_dough(x, y) - h_target(x, y) [mm], where h is the height of the lowest
      disc of radius --probe (8 mm) resting on the surface at (x, y), minus
      the half-spacing by which particles sit under the true surface (--bias,
      calibrated on ideal fills); no dough there = table height
  C   carving contrast: over the target's carved part (more than 5 mm below
      its rim), the mean depth of the dough below its own rim height, divided
      by the same for the target.  0 = flat, 1 = carved as deep as the target.
      nan for flat targets.
  spill   fraction of particles outside the footprint (5 mm margin)

Usage: height_error.py <run_dir> [...] --target-mesh <obj> [--every 2]
Prints first, best and last H with C and spill, per run.
"""
import argparse
import glob
import os.path as op
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, op.dirname(op.abspath(__file__)))
import shape_distance as sd  # noqa: E402
import shape_metrics as sm  # noqa: E402
from height_map import top_height  # noqa: E402


class HeightTarget:
    def __init__(self, target, probe=0.008, step=0.0025, bias=0.0):
        self.lo, self.hi, self.probe, self.bias = target.lo, target.hi, probe, bias
        ax = [np.arange(a + step / 2, b, step)
              for a, b in zip(self.lo[:2], self.hi[:2])]
        self.xy = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 2)
        z = np.array([top_height(target, x, y) for x, y in self.xy])
        self.h_raw = z  # target surface height, not probed
        self.h = self.probed(np.c_[self.xy, z])
        self.carved = self.h < self.hi[2] - 0.005
        self.rim = ~self.carved

    def probed(self, pts):
        """Highest point within `probe` of each grid xy (table if none)."""
        near = cKDTree(pts[:, :2]).query_ball_point(self.xy, self.probe)
        return np.array([pts[i, 2].max() if i else self.lo[2] for i in near])

    def score(self, P):
        h = self.probed(P)
        h = np.where(h > self.lo[2], h + self.bias, h)
        H = 1e3 * np.sqrt(np.mean((h - self.h) ** 2))
        C = np.nan
        if self.carved.any():
            depth = self.h[self.rim].mean() - self.h[self.carved].mean()
            C = (h[self.rim].mean() - h[self.carved].mean()) / depth
        out = np.any((P[:, :2] < self.lo[:2] - 0.005) |
                     (P[:, :2] > self.hi[:2] + 0.005), axis=1).mean()
        return H, C, out


BIAS = 0.0025


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--target-mesh", required=True)
    ap.add_argument("--every", type=float, default=2)
    ap.add_argument("--bias", type=float, default=BIAS)
    a = ap.parse_args()
    T = HeightTarget(sd.MeshTarget(sd.load_obj(a.target_mesh)), bias=a.bias)
    for run in a.runs:
        log = glob.glob(op.join(run, "simlog-*"))[0]
        fr = sm.particle_frames(log, sorted({0.5, *np.arange(1, 1e4, a.every)} | {-1}))
        s = [(t, *T.score(P)) for t, P in fr]
        b = min(s, key=lambda r: r[1])
        f = lambda r: f"H {r[1]:5.2f} C {r[2]:5.2f} spill {r[3]:.2f} @{r[0]:.0f}s"
        print(f"{op.basename(op.normpath(run))}: first {f(s[0])} | best {f(b)} | last {f(s[-1])}")


if __name__ == "__main__":
    main()
