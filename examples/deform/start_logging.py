"""Start an LCM log for a deformable experiment.

Usage:  python examples/deform/start_logging.py <log_type> <folder_path>

Creates <folder_path>/<year>/<MM_DD_YY>/<NNNNNN>/ holding the LCM log
<log_type>log-<NNNNNN>, copies of the controller and simulator parameter files,
and git_state.txt with the HEAD commit and diff of dairlib, c3 and
elastoplastic_drake.  The run directory is printed on the first line of stdout
so wrapper scripts can find it.
"""

import codecs
import glob
import os
import os.path as op
import shutil
import subprocess
import sys
from datetime import date

import yaml

DAIR_PATH = op.abspath(op.join(op.dirname(__file__), "../../"))
CONTROLLER_PARAMS_PATH = op.join(
    DAIR_PATH, "examples", "deform", "parameters",
    "deform_controller_params.yaml")
OTHER_REPOS = {
    "c3": op.expanduser("~/c3"),
    "elastoplastic_drake": op.expanduser("~/mpm_drake/elastoplastic_drake"),
}
SIM_PARAMS_DIR = op.join(OTHER_REPOS["elastoplastic_drake"], "examples",
                         "multibody", "deformable", "parameters")
# In a sweep snapshot (see snapshot_sweep.py) DAIR_PATH is the snapshot's
# dairlib mirror: record the code state frozen at snapshot time, and the
# simulator parameters the snapshot's simulator reads.
SNAPSHOT_GIT_STATE = op.join(DAIR_PATH, "snapshot_git_state.txt")
SNAPSHOT_ENV = op.join(DAIR_PATH, "snapshot_env.sh")
if op.isfile(SNAPSHOT_ENV):
    with open(SNAPSHOT_ENV) as f:
        for line in f:
            if line.startswith("SIM_PARAMS_DIR="):
                SIM_PARAMS_DIR = line.split("=", 1)[1].strip()


def git_state(repo_path):
    """Returns 'HEAD <hash> (<branch>)' plus the working-tree diff."""
    try:
        head = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=repo_path).decode().strip()
        branch = subprocess.check_output(
            ["git", "rev-parse", "--abbrev-ref", "HEAD"],
            cwd=repo_path).decode().strip()
        diff = subprocess.check_output(["git", "diff"], cwd=repo_path)
        diff = codecs.getdecoder("unicode_escape")(diff)[0]
        return f"HEAD {head} ({branch})\n\ngit diff:\n\n{diff}"
    except (subprocess.CalledProcessError, FileNotFoundError) as e:
        return f"unavailable: {e}"


def find_lcm_logger():
    for candidate in [shutil.which("lcm-logger"),
                      "/opt/lcm/1.4.0/bin/lcm-logger"]:
        if candidate and op.exists(candidate):
            return candidate
    raise FileNotFoundError("lcm-logger not found")


def main(log_type, folder_path):
    curr_date = date.today().strftime("%m_%d_%y")
    year = date.today().strftime("%Y")
    logdir = f"{folder_path}/{year}/{curr_date}"
    os.makedirs(logdir, exist_ok=True)
    os.chdir(logdir)

    # Determine log number.  os.mkdir is atomic, so two loggers started at the
    # same time (parallel runs) never share a directory.
    directory_names = [op.basename(d) for d in glob.glob(op.join(logdir, "*"))
                       if op.isdir(d)]
    numbers = [int(name) for name in directory_names if name.isdigit()]
    n = max(numbers) + 1 if numbers else 0
    while True:
        log_num = str(n).zfill(6)
        try:
            os.mkdir(log_num)
            break
        except FileExistsError:
            n += 1

    # Record the code state.  commit_tag_<NNNNNN> (dairlib only, beside the run
    # directory) is kept for compatibility with older logs.
    if op.isfile(SNAPSHOT_GIT_STATE):
        with open(SNAPSHOT_GIT_STATE) as f:
            full_state = f.read()
        dairlib_state = full_state
    else:
        dairlib_state = git_state(DAIR_PATH)
        full_state = f"=== dairlib ({DAIR_PATH})\n{dairlib_state}\n\n"
        for name, path in OTHER_REPOS.items():
            full_state += f"=== {name} ({path})\n{git_state(path)}\n\n"
    with open(f"commit_tag_{log_num}", "w") as f:
        f.write(dairlib_state)

    os.chdir(log_num)
    with open("git_state.txt", "w") as f:
        f.write(full_state)

    # Copy parameter files:  the controller's main file, every file it points
    # to, and the simulator's parameter files.
    shutil.copy2(CONTROLLER_PARAMS_PATH, op.basename(CONTROLLER_PARAMS_PATH))
    with open(CONTROLLER_PARAMS_PATH) as f:
        controller_params = yaml.load(f, Loader=yaml.FullLoader)
    for key, value in controller_params.items():
        if key.endswith("_file") and isinstance(value, str):
            path = op.join(DAIR_PATH, value)
            if op.isfile(path):
                shutil.copy2(path, op.basename(path))
    os.makedirs("sim_parameters", exist_ok=True)
    for path in glob.glob(op.join(SIM_PARAMS_DIR, "*.yaml")):
        shutil.copy2(path, "sim_parameters")

    print(op.abspath("."), flush=True)

    # Begin logging.
    logname = f"{log_type}log-{log_num}"
    subprocess.run([find_lcm_logger(), "-f", logname])


if __name__ == "__main__":
    if len(sys.argv) < 3:
        print(f"Usage: python {sys.argv[0]} <log_type> <folder_path>")
        sys.exit(1)
    main(sys.argv[1], sys.argv[2])
