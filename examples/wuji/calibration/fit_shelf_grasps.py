"""Shelf grasps for the 15-deg substep tests: for each cube yaw 0..75 (and
the same grasp for +90), several fit_shelf_grasp.py candidates (palm
clearance on/off, the thumb at -10/0/+10 mm along its face), in parallel; keeps
the one with the smallest summed thumb, index and pinky tip error.
  python3 examples/wuji/calibration/fit_shelf_grasps.py <tag> [fit flags...]
e.g. sides --index=+x  ->  <hand>_shelf_grasp_sides_yaw<deg>.json."""
import itertools
import json
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
tag, flags = sys.argv[1], sys.argv[2:]
work = Path(tempfile.mkdtemp(prefix="shelf_grasps_"))
YAWS = (0, 15, 30, 45, 60, 75)
VARIANTS = list(itertools.product(("1", "0"), ("-0.01", "0", "0.01")))


def fit(job):
    yaw, (palm, along) = job
    out = work / f"y{yaw}_p{palm}_a{along}.json"
    log = subprocess.run(
        [sys.executable, str(HERE / "fit_shelf_grasp.py"), "right", f"--cube_yaw={yaw}",
         f"--palm_clear={palm}", f"--thumb_along={along}", f"--out={out}", *flags],
        capture_output=True, text=True, timeout=3600).stdout
    m = re.search(r"tip errors \(mm\): \[([^\]]*)\]", log)
    if not m or not out.exists():
        return yaw, palm, along, None, None
    e = [float(v) for v in m.group(1).split()]
    return yaw, palm, along, e[0] + e[1] + e[4], e


with ThreadPoolExecutor(12) as pool:
    results = list(pool.map(fit, [(y, v) for y in YAWS for v in VARIANTS]))
for yaw in YAWS:
    done = [r for r in results if r[0] == yaw and r[3] is not None]
    for r in sorted(done, key=lambda r: r[3]):
        print("yaw %2d palm %s thumb %5s: thumb+index+pinky %6.1f mm, tips %s" % (
            r[0], r[1], r[2], r[3], r[4]))
    if not done:
        print("yaw %d: no feasible candidate" % yaw); continue
    best = min(done, key=lambda r: r[3])
    for k in (0, 90):
        shutil.copy(work / f"y{yaw}_p{best[1]}_a{best[2]}.json",
                    HERE / f"right_shelf_grasp_{tag}_yaw{yaw + k}.json")
    print("yaw %d: kept palm %s thumb %s (%.1f mm)" % (yaw, best[1], best[2], best[3]))
