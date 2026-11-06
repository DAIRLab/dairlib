import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

"""Exercise the actual simulation/planner/OSC executables over isolated LCM."""
import json
import os
from contextlib import contextmanager
from pathlib import Path
import random
import signal
import subprocess
import tempfile
import time
import unittest
from unittest import mock

import lcm
import numpy as np
from model import REPO, ROOT, RobotModel, task_root
from query_LLM import base
from query_LLM_pd import pd


ROOT = task_root()

class ProcessTest(unittest.TestCase):
    def test_optuna_ctrl_c_reaps_all_workers(self):
        self.check_optuna_interrupt(signal.SIGINT, during_startup=False)

    def test_optuna_ctrl_c_during_startup_reaps_all_workers(self):
        self.check_optuna_interrupt(signal.SIGINT, during_startup=True)

    def test_optuna_sigterm_reaps_all_workers(self):
        self.check_optuna_interrupt(signal.SIGTERM, during_startup=False)

    def test_optuna_sighup_reaps_all_workers(self):
        self.check_optuna_interrupt(signal.SIGHUP, during_startup=False)

    def check_optuna_interrupt(self, signum, *, during_startup):
        import yaml
        url = f"udpm://239.255.76.67:{random.randrange(22000, 45000)}?ttl=0"
        channels = yaml.safe_load((task_root("pivot") / "parameters/lcm_channels_simulation.yaml").read_text())
        observer = lcm.LCM(url)
        received = []
        observer.subscribe(channels["sampling_c3_debug_channel"], lambda *args: received.append(True))
        children = set()
        trial_directories = set()
        with tempfile.TemporaryDirectory() as directory:
            with open(Path(directory) / "tuner.log", "w+") as log:
                tuner = subprocess.Popen(
                    [sys.executable, str(task_root("pivot") / "optuna_trifinger.py"),
                     "--trials=1", "--duration=30", f"--lcm-url={url}",
                     f"--storage=sqlite:///{directory}/study.db"],
                    cwd=REPO, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    deadline = time.monotonic() + 15
                    while tuner.poll() is None and time.monotonic() < deadline:
                        pids = Path(f"/proc/{tuner.pid}/task/{tuner.pid}/children").read_text().split()
                        children.update(map(int, pids))
                        for pid in children:
                            command = Path(f"/proc/{pid}/cmdline")
                            if command.exists():
                                for arg in command.read_bytes().split(b"\0"):
                                    if arg.startswith(b"--controller_parameters="):
                                        trial_directories.add(Path(os.fsdecode(arg.split(b"=", 1)[1])).parent)
                        if (during_startup and len(children) >= 2) or (not during_startup and received):
                            break
                        observer.handle_timeout(10)
                    self.assertGreaterEqual(len(children), 2 if during_startup else 3)
                    if not during_startup:
                        self.assertTrue(received, "C3 never published before interrupt")
                    # Match the signal delivered by terminal Ctrl-C and repeat
                    # it while shutdown is in progress.
                    for _ in range(3):
                        if tuner.poll() is None:
                            os.killpg(tuner.pid, signum)
                        time.sleep(.02)
                    tuner.wait(timeout=10)
                    log.seek(0)
                    output = log.read()
                    for pid in children:
                        self.assertFalse(Path(f"/proc/{pid}").exists(), f"Worker {pid} survived interrupt")
                    self.assertTrue(trial_directories)
                    for path in trial_directories:
                        self.assertFalse(path.exists(), f"Trial files survived interrupt: {path}")
                    self.assertEqual(tuner.returncode, 130, output)
                    self.assertNotIn("Traceback", output)
                finally:
                    if tuner.poll() is None:
                        tuner.kill()
                        tuner.wait()
                    for pid in children:
                        try:
                            os.killpg(pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass

    def test_optuna_rejects_an_occupied_bus_before_launching_workers(self):
        import yaml
        from optuna_trifinger import LcmBusInUseError, run_trial, task_defaults
        url = f"udpm://239.255.76.67:{random.randrange(22000, 45000)}?ttl=0"
        bus = lcm.LCM(url)
        channels = yaml.safe_load((task_root("pivot") / "parameters/lcm_channels_simulation.yaml").read_text())
        received = []
        bus.subscribe(channels["object_state_channels"][0], lambda *args: received.append(True))
        binary = REPO / "bazel-bin/examples/trifinger_LLM/trifinger_sim"
        process = subprocess.Popen([str(binary), "--task=pivot", f"--lcm_url={url}"],
                                   cwd=REPO, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            deadline = time.monotonic() + 5
            while not received and time.monotonic() < deadline:
                bus.handle_timeout(10)
            self.assertTrue(received, "Existing simulator did not publish state")
            with mock.patch("optuna_trifinger.subprocess.Popen") as launch:
                with self.assertRaisesRegex(LcmBusInUseError, "already active"):
                    run_trial(yaml.safe_load(task_defaults("pivot")["options"].read_text()),
                              binary, duration=4., timeout=30., lcm_url=url, task="pivot")
                launch.assert_not_called()
        finally:
            process.terminate()
            process.wait(timeout=5)

    def test_optuna_uses_three_lcm_processes_and_cleans_up(self):
        self.check_optuna_processes("yaw_180")

    def test_pivot_optuna_uses_shared_processes_and_separate_channels(self):
        self.check_optuna_processes("pivot")

    @contextmanager
    def capture_trials(self, directory):
        import yaml
        original_temporary = tempfile.TemporaryDirectory
        original_popen = subprocess.Popen
        records = []
        def temporary_trial(*args, **kwargs):
            return original_temporary(*args, dir=directory, **kwargs)
        def launch(command, **kwargs):
            self.assertEqual(kwargs["stdout"], subprocess.DEVNULL)
            self.assertEqual(kwargs["stderr"], subprocess.DEVNULL)
            controller_file = Path(next(argument.split("=", 1)[1] for argument in command
                                        if argument.startswith("--controller_parameters=")))
            self.assertFalse(list(controller_file.parent.glob("*.log")))
            controller = yaml.safe_load(controller_file.read_text())
            channels = yaml.safe_load(Path(controller["lcm_channels_simulation_file"]).read_text())
            process = original_popen(command, **kwargs)
            records.append((process, channels))
            return process
        with mock.patch("optuna_trifinger.tempfile.TemporaryDirectory", side_effect=temporary_trial), \
                mock.patch("optuna_trifinger.subprocess.Popen", side_effect=launch):
            yield records

    def check_optuna_processes(self, task):
        import os
        import threading
        import yaml
        from optuna_trifinger import task_defaults, run_trial
        options = yaml.safe_load(task_defaults(task)["options"].read_text())
        channels = yaml.safe_load((task_root(task) / "parameters/lcm_channels_simulation.yaml").read_text())
        url = f"udpm://239.255.76.67:{random.randrange(22000, 45000)}?ttl=0"
        # Observe the standard visualizer channels independently of the tuner.
        observer = lcm.LCM(url)
        received = set()
        watched = {channels["franka_state_channel"], channels["object_state_channels"][0],
                   channels["tracking_trajectory_actor_channel"], channels["sampling_c3_debug_channel"],
                   channels["LLM_sample"], channels["LLM_subgoal"]}
        for channel in watched:
            observer.subscribe(channel, lambda name, data: received.add(name))
        stop = threading.Event()
        def listen():
            while not stop.is_set():
                observer.handle_timeout(20)
        listener = threading.Thread(target=listen, daemon=True)
        listener.start()
        with tempfile.TemporaryDirectory() as directory:
            try:
                with self.capture_trials(directory) as records:
                    metrics = run_trial(options, REPO / "bazel-bin/examples/trifinger_LLM/trifinger_sim",
                                        duration=4., timeout=30., lcm_url=url, task=task)
            finally:
                stop.set()
                listener.join(timeout=1)
            self.assertEqual(received, watched)
            self.assertGreater(metrics["active_updates"], 5)
            self.assertGreater(metrics["tracking_messages"], 5)
            self.assertGreater(metrics["osc_commands"], 100)
            self.assertGreater(metrics["wall_seconds"], 2.)
            self.assertTrue(np.isfinite(metrics["score"]))
            self.assertEqual(list(Path(directory).iterdir()), [])
            self.assertEqual(len(records), 3)
            self.assertEqual(len({process.pid for process, _ in records}), 3)
            for process, trial_channels in records:
                self.assertEqual(trial_channels, channels)
                with self.assertRaises(ProcessLookupError):
                    os.kill(process.pid, 0)

    def test_optuna_timeout_cleans_up_lcm_processes(self):
        import os
        import yaml
        from optuna_trifinger import BASE_OPTIONS, run_trial
        with tempfile.TemporaryDirectory() as directory:
            with self.capture_trials(directory) as records:
                with self.assertRaisesRegex(RuntimeError, "exceeded.*wall time"):
                    run_trial(yaml.safe_load(BASE_OPTIONS.read_text()),
                              REPO / "bazel-bin/examples/trifinger_LLM/trifinger_sim",
                              duration=10., timeout=.5,
                              lcm_url=f"udpm://239.255.76.67:{random.randrange(22000, 45000)}?ttl=0")
            self.assertGreaterEqual(len(records), 2)
            self.assertEqual(list(Path(directory).iterdir()), [])
            for process, _ in records:
                with self.assertRaises(ProcessLookupError):
                    os.kill(process.pid, 0)

    def test_c3_moves_on_repeated_entries(self):
        import yaml
        channels = yaml.safe_load((ROOT / "parameters/lcm_channels_simulation.yaml").read_text())
        model = RobotModel()
        bus_url = f"udpm://239.255.76.67:{random.randrange(22000, 45000)}?ttl=0"
        bus = lcm.LCM(bus_url)
        states, modes, plans, entries = {}, {}, {}, []
        active = False
        def actual(channel, data):
            message = base.dairlib.lcmt_c3_state.decode(data)
            states[message.utime] = np.asarray(message.state[:9])
        def debug(channel, data):
            nonlocal active
            message = base.dairlib.lcmt_sampling_c3_debug.decode(data)
            if message.is_c3_mode and not active:
                entries.append(message.utime)
            active = message.is_c3_mode
            modes[message.utime] = len(entries) if active else 0
        def tracking(channel, data):
            message = base.dairlib.lcmt_timestamped_saved_traj.decode(data)
            for block in message.saved_traj.trajectories:
                if block.trajectory_name == "end_effector_position_target":
                    plans[message.utime] = np.asarray(block.datapoints)
        bus.subscribe(channels["c3_actual_state_channel"], actual)
        bus.subscribe(channels["sampling_c3_debug_channel"], debug)
        bus.subscribe(channels["tracking_trajectory_actor_channel"], tracking)
        processes, logs = [], []
        with tempfile.TemporaryDirectory() as directory:
            # Shorten only the private watchdog so both physical attempts fit
            # in the test. Models, costs, solver settings, and OSC are production.
            progress = yaml.safe_load((ROOT / "parameters/progress_params_c3plus.yaml").read_text())
            progress.update(progress_enforced_over_n_loops=20, progress_enforced_cost_drop=1.)
            progress_file = Path(directory) / "progress.yaml"
            progress_file.write_text(yaml.safe_dump(progress))
            config = yaml.safe_load((ROOT / "parameters/sampling_c3_controller_params.yaml").read_text())
            config["progress_params_file"] = str(progress_file)
            config_file = Path(directory) / "controller.yaml"
            config_file.write_text(yaml.safe_dump(config))
            try:
                for name, args in (("trifinger_osc_controller", []),
                                   ("trifinger_LLM_c3_controller", [f"--controller_parameters={config_file}"]),
                                   ("trifinger_sim", ["--duration=10", "--realtime_rate=1"])):
                    log = open(Path(directory) / f"{name}.log", "w+")
                    logs.append(log)
                    binary = REPO / "bazel-bin/examples/trifinger_LLM" / name
                    processes.append(subprocess.Popen([str(binary), f"--lcm_url={bus_url}", *args],
                                                       cwd=REPO, stdout=log, stderr=subprocess.STDOUT))
                deadline = time.monotonic() + 18
                while time.monotonic() < deadline and all(p.poll() is None for p in processes):
                    bus.handle_timeout(10)
                    if sum(modes.get(t) == 2 for t in states) >= 15:
                        break
                    if states and not active:
                        samples = ([[.04, .081, .05], [.09, -.07, .05], [-.09, -.07, .05]]
                                   if not entries else
                                   [[.04, .09, .05], [.09, -.08, .05], [-.09, -.08, .05]])
                        quat = np.asarray([.9553, 0, 0, -.2955] if not entries else [.9211, 0, 0, -.3894])
                        position = [0, -.01, .052] if not entries else [-.0058, -.02, .052]
                        bus.publish(channels["LLM_sample"], base.create_sample_message(
                            samples, num_end_effectors=3).encode())
                        bus.publish(channels["LLM_subgoal"], base.create_subgoal_message(
                            [position], [(quat / np.linalg.norm(quat)).tolist()], ee_pos=samples,
                            num_end_effectors=3).encode())
                self.assertGreaterEqual(len(entries), 2, "C3 did not re-enter after repositioning")
                for attempt in (1, 2):
                    stamps = sorted(t for t in states if modes.get(t) == attempt)
                    self.assertGreater(len(stamps), 10)
                    measured = np.asarray([states[t] for t in stamps])
                    self.assertGreater(np.abs(measured - measured[0]).max(), .005,
                                       f"No physical fingertip motion in C3 attempt {attempt}")
                    for stamp in stamps:
                        if stamp in plans:
                            self.assertTrue(np.all(plans[stamp] >= model.lower.reshape(9, 1) - 1e-8))
                            self.assertTrue(np.all(plans[stamp] <= model.upper.reshape(9, 1) + 1e-8))
            except Exception:
                for log in logs:
                    log.flush(); log.seek(0); print(log.read()[-2000:])
                raise
            finally:
                for process in processes:
                    if process.poll() is None:
                        process.terminate()
                for process in processes:
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill(); process.wait()
                for log in logs:
                    log.close()

    def test_c3_all_fingers_reposition_before_mode_entry(self):
        import yaml
        channels = yaml.safe_load((ROOT / "parameters/lcm_channels_simulation.yaml").read_text())
        url = f"udpm://239.255.76.67:{random.randrange(22000, 45000)}?ttl=0"
        bus = lcm.LCM(url)
        model = RobotModel()
        observations, active = {}, []
        def actual(channel, data):
            message = base.dairlib.lcmt_c3_state.decode(data)
            observations[message.utime] = np.asarray(message.state[:9]).reshape(3, 3)
        def debug(channel, data):
            message = base.dairlib.lcmt_sampling_c3_debug.decode(data)
            if message.is_c3_mode:
                active.append(message.utime)
        bus.subscribe(channels["c3_actual_state_channel"], actual)
        bus.subscribe(channels["sampling_c3_debug_channel"], debug)
        sample = base.create_sample_message(model.initial, num_end_effectors=3)
        goal = base.create_subgoal_message([[0, 0, .052]], [[0, 0, 0, 1]],
                                           ee_pos=model.initial, num_end_effectors=3)
        processes, logs = [], []
        with tempfile.TemporaryDirectory() as directory:
            try:
                for name, args in (("trifinger_osc_controller", []),
                                    ("trifinger_LLM_c3_controller", []),
                                    ("trifinger_sim", ["--duration=8", "--realtime_rate=1"])):
                    log = open(Path(directory) / f"{name}.log", "w+")
                    logs.append(log)
                    binary = REPO / "bazel-bin/examples/trifinger_LLM" / name
                    processes.append(subprocess.Popen([str(binary), f"--lcm_url={url}", *args],
                                                       cwd=REPO, stdout=log, stderr=subprocess.STDOUT))
                deadline = time.monotonic() + 20
                while time.monotonic() < deadline:
                    bus.handle_timeout(20)
                    if active and active[0] in observations:
                        break
                    if observations:
                        bus.publish(channels["LLM_sample"], sample.encode())
                        bus.publish(channels["LLM_subgoal"], goal.encode())
                    if any(process.poll() is not None for process in processes):
                        break
                self.assertTrue(active, "C3 never started after repositioning all fingertips")
                self.assertIn(active[0], observations)
                prior = np.asarray([p for stamp, p in observations.items() if stamp < active[0]])
                self.assertGreater(len(prior), 2)
                radial_motion = np.linalg.norm(prior[:, :, :2], axis=2).max(axis=0) - np.linalg.norm(model.initial[:, :2], axis=1)
                self.assertTrue(np.all(radial_motion > .02), radial_motion)
                errors = np.linalg.norm(observations[active[0]] - model.initial, axis=1)
                self.assertTrue(np.all(errors <= .003 + 1e-7), errors)
            except Exception:
                for log in logs:
                    log.flush(); log.seek(0)
                    print(log.read()[-4000:])
                raise
            finally:
                for process in processes:
                    if process.poll() is None:
                        process.terminate()
                for process in processes:
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill(); process.wait()
                for log in logs:
                    log.close()

    def test_pd_reposition_playback_and_no_replay(self):
        import yaml
        channels = yaml.safe_load((ROOT / "parameters/lcm_channels_simulation.yaml").read_text())
        url = f"udpm://239.255.76.67:{random.randrange(22000, 45000)}?ttl=0"
        bus = lcm.LCM(url)
        model = RobotModel()
        observations, modes = [], []
        def actual(channel, data):
            message = base.dairlib.lcmt_c3_state.decode(data)
            observations.append((message.utime*1e-6, np.asarray(message.state[:9]).reshape(3, 3)))
        def debug(channel, data):
            message = base.dairlib.lcmt_sampling_c3_debug.decode(data)
            modes.append((message.utime*1e-6, message.is_c3_mode))
        bus.subscribe(channels["c3_actual_state_channel"], actual)
        bus.subscribe(channels["sampling_c3_debug_channel"], debug)
        p = np.tile(model.initial.reshape(9), (100, 1))
        p[:, 0] += np.linspace(0, .01, 100)
        v = np.vstack((np.diff(p, axis=0)/.05, np.zeros(9)))
        data = {"dt": .05, "trajectory": [
            {"t": k*.05, "position": position.tolist(), "velocity": velocity.tolist()}
            for k, (position, velocity) in enumerate(zip(p, v))]}
        trajectory = pd.create_trajectory_message(data, num_end_effectors=3, plan_id="trifinger-process-test")
        sample = base.create_sample_message(model.initial, num_end_effectors=3)
        subgoal = base.create_subgoal_message([[0,0,.052]], [[0,0,0,1]],
                    ee_pos=model.initial, num_end_effectors=3)
        processes = []
        with tempfile.TemporaryDirectory() as directory:
            logs = []
            try:
                for name, extra in (("trifinger_osc_controller", []),
                                    ("trifinger_LLM_pd_controller", []),
                                    ("trifinger_sim", ["--duration=8", "--realtime_rate=1"])):
                    binary = REPO / "bazel-bin/examples/trifinger_LLM" / name
                    if not binary.is_file():
                        self.fail(f"Build //examples/trifinger_LLM:{name} before this test")
                    log = open(Path(directory)/f"{name}.log", "w+")
                    logs.append(log)
                    processes.append(subprocess.Popen([str(binary), f"--lcm_url={url}", *extra],
                                                      cwd=REPO, stdout=log, stderr=subprocess.STDOUT))
                deadline = time.monotonic()+20
                while time.monotonic() < deadline and processes[-1].poll() is None:
                    bus.handle_timeout(20)
                    if observations:
                        bus.publish(channels["LLM_sample"], sample.encode())
                        bus.publish(channels["LLM_subgoal"], subgoal.encode())
                        bus.publish(channels["LLM_ee_trajectory"], trajectory.encode())
                for _ in range(10): bus.handle_timeout(10)
                self.assertEqual(processes[-1].poll(), 0, "Simulator did not complete")
                self.assertGreater(len(observations), 80)
                active = [t for t, mode in modes if mode]
                self.assertTrue(active, "PD never started after repositioning")
                self.assertGreater(max(active)-min(active), 4.7)
                self.assertFalse(modes[-1][1], "Consumed plan replayed")
                withdrawal = [p for t,p in observations if t < min(active)]
                self.assertTrue(withdrawal)
                radii = np.linalg.norm(np.asarray(withdrawal)[:, :, :2], axis=2)
                self.assertTrue(np.all(radii.max(axis=0)-np.linalg.norm(model.initial[:, :2], axis=1) > .02))
                self.assertGreater(max(p[0,0] for t,p in observations if t > min(active)+3), .006)
                positions = np.asarray([p for t,p in observations if min(active) <= t <= max(active)])
                self.assertLess(np.maximum(positions-model.upper, model.lower-positions).max(), .002)
            except Exception:
                for log in logs:
                    log.flush(); log.seek(0)
                    print(log.read()[-4000:])
                raise
            finally:
                for process in processes:
                    if process.poll() is None: process.terminate()
                for process in processes:
                    try: process.wait(timeout=5)
                    except subprocess.TimeoutExpired: process.kill(); process.wait()
                for log in logs: log.close()


if __name__ == "__main__":
    unittest.main()
