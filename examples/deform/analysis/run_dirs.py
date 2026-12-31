"""Find the files of our runs in time order, over all years.  The logs lie in
<root>/<year>/<month>_<day>_<yy>/<number>; ours start on December 20, 2026."""
import glob
import os.path as op

LOGS = "/home/bibit/logs"


def of(run, exps):
    """Does the scored run belong to one of the experiments?  "E-392:SC3 final" means the runs of
    E-392 whose note contains "SC3 final"."""
    return any(run["exp"] == e.split(":")[0] and e.partition(":")[2] in run["note"] for e in exps)


def files(name, logs=LOGS):
    """All <run>/<name>.  `logs`: the root, or the folder of one year."""
    found = glob.glob(op.join(logs, "20[2-9][0-9]", "*_*_*", "*", name))
    found += glob.glob(op.join(logs, "*_*_*", "*", name))

    def key(f):
        month, day, year = op.basename(op.dirname(op.dirname(f))).split("_")
        return year, month, day, f
    return sorted((f for f in found if key(f)[:3] >= ("26", "12", "20")), key=key)
