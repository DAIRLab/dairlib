"""Starts lcm-logger in a new numbered log folder with a parameter snapshot.

Usage: python3 start_logging.py <log_type> <demo> <folder_path>

  log_type     sim or hw (log file is <log_type>log-<NNNNNN>).
  demo         A sampling_c3 demo name (e.g. block_ramp), whose parameters are
               examples/sampling_c3/<demo>/parameters, or a path under examples/
               containing a parameters/ folder (e.g. trifinger_LLM/jack).
  folder_path  Root folder; logs go to <folder_path>/<YYYY>/<MM_DD_YY>/<NNNNNN>/.

Besides the log, the folder receives: <prefix>_<NNNNNN>.yaml copies of the
files referenced by sampling_c3_controller_params.yaml (the names
process_lcm_logs.py reads), the whole parameters/ folder, the object models,
experiment_info.yaml (demo, parameter folder, git commit), and the git diff.
The script then execs lcm-logger, so stopping this process stops the logger.
"""
import glob
import os
import os.path as op
import shutil
import subprocess
import sys
from datetime import date, datetime

import yaml

LCM_LOGGER = '/opt/lcm/1.4.0/bin/lcm-logger'

# Prefixes match the historical names read by process_lcm_logs.py.
PARAM_FILE_PREFIXES = {
    'sampling_c3_options_file': 'sampling_c3_params',
    'reposition_params_file': 'repos_params',
    'progress_params_file': 'progress_params',
    'sampling_params_file': 'sampling_params',
    'goal_params_file': 'goal_params',
    'sim_params_file': 'sim_params',
    'osc_params_file': 'osc_params',
    'osqp_settings_file': 'osqp_params',
    'osc_qp_settings_file': 'osc_qp_params',
    'lcm_channels_simulation_file': 'lcm_channels_simulation',
    'lcm_channels_hardware_file': 'lcm_channels_hardware',
}


def resolve_params_dir(dair, demo):
    sampling_c3 = op.join(dair, 'examples', 'sampling_c3', demo, 'parameters')
    if op.isdir(sampling_c3):
        return sampling_c3
    other = op.join(dair, 'examples', demo, 'parameters')
    if op.isdir(other):
        return other
    raise FileNotFoundError(
        f'No parameters folder for "{demo}" (tried {sampling_c3} and {other})')


def next_log_number(logdir):
    numbers = [int(op.basename(d)) for d in glob.glob(op.join(logdir, '*'))
               if op.isdir(d) and op.basename(d).isdigit()]
    return str(max(numbers) + 1 if numbers else 0).zfill(6)


def copy_if_exists(src, dst):
    if src and op.isfile(src):
        shutil.copy(src, dst)
        return True
    print(f'[start_logging] Warning: not found, not copied: {src}')
    return False


def prepare_log_folder(log_type, demo, folder_path, controller_params_path=None,
                       extra_info=None):
    """Creates <folder_path>/<YYYY>/<MM_DD_YY>/<NNNNNN>/ with the parameter
    snapshot and returns (log_folder, log file path, log number).

    controller_params_path overrides the demo's sampling_c3_controller_params.yaml
    (e.g. a per-trial copy); the snapshot then records that file and the files
    it references. extra_info is merged into experiment_info.yaml.
    """
    dair = op.abspath(op.join(op.dirname(__file__), '../../'))
    params_dir = resolve_params_dir(dair, demo)
    curr_date = date.today().strftime('%m_%d_%y')
    year = date.today().strftime('%Y')
    logdir = op.join(folder_path, year, curr_date)
    os.makedirs(logdir, exist_ok=True)
    log_num = next_log_number(logdir)
    log_folder = op.join(logdir, log_num)
    os.makedirs(log_folder, exist_ok=True)
    logname = op.join(log_folder, f'{log_type}log-{log_num}')

    if controller_params_path is None:
        controller_params_path = op.join(params_dir,
                                         'sampling_c3_controller_params.yaml')
    controller_params_path = op.join(dair, controller_params_path)
    with open(controller_params_path) as f:
        controller_params = yaml.safe_load(f)

    # Referenced parameter files, with the historical <prefix>_<num> names.
    shutil.copy(controller_params_path, op.join(
        log_folder, f'sampling_c3_controller_params_{log_num}.yaml'))
    for key, prefix in PARAM_FILE_PREFIXES.items():
        rel = controller_params.get(key)
        if rel:
            copy_if_exists(op.join(dair, rel),
                           op.join(log_folder, f'{prefix}_{log_num}.yaml'))
    # Every file in the example's parameters folder (task-specific extras).
    shutil.copytree(params_dir, op.join(log_folder, 'parameters'),
                    dirs_exist_ok=True)
    # The snapshot's controller params are the ones actually used.
    shutil.copy(controller_params_path, op.join(
        log_folder, 'parameters', 'sampling_c3_controller_params.yaml'))

    # Object models (controller and simulation), original extensions.
    sim_params = {}
    sim_rel = controller_params.get('sim_params_file')
    if sim_rel and op.isfile(op.join(dair, sim_rel)):
        with open(op.join(dair, sim_rel)) as f:
            sim_params = yaml.safe_load(f) or {}
    models = {'object_c3': controller_params.get('object_models', []),
              'object_sim': sim_params.get('object_models', [])}
    for label, paths in models.items():
        for i, rel in enumerate(paths):
            ext = op.splitext(rel)[1]
            copy_if_exists(op.join(dair, rel),
                           op.join(log_folder, f'{label}_{i}_{log_num}{ext}'))

    # Git state.
    try:
        commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'],
                                         cwd=dair, text=True).strip()
        diff = subprocess.check_output(['git', 'diff', 'HEAD'], cwd=dair)
        with open(op.join(log_folder, f'git_diff_{log_num}.diff'), 'wb') as f:
            f.write(diff)
    except (subprocess.CalledProcessError, OSError) as e:
        commit = f'unavailable ({e})'

    info = {
        'demo': demo,
        'log_type': log_type,
        'log_file': op.basename(logname),
        'params_dir': op.relpath(params_dir, dair),
        'controller_params': op.relpath(controller_params_path, dair),
        'git_commit': commit,
        'started': datetime.now().isoformat(timespec='seconds'),
    }
    info.update(extra_info or {})
    with open(op.join(log_folder, 'experiment_info.yaml'), 'w') as f:
        yaml.safe_dump(info, f, sort_keys=False)
    return log_folder, logname, log_num


def main(log_type, demo, folder_path):
    _, logname, _ = prepare_log_folder(log_type, demo, folder_path)
    print(f'[start_logging] Logging to {logname}', flush=True)
    # Replace this process so a procman stop signals lcm-logger directly.
    os.execv(LCM_LOGGER, [LCM_LOGGER, '-f', logname])


if __name__ == '__main__':
    if len(sys.argv) < 4:
        print(f'Usage: python {sys.argv[0]} <log_type> <demo> <folder_path>')
        sys.exit(1)
    main(sys.argv[1], sys.argv[2], sys.argv[3])
