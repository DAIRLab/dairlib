#!/usr/bin/env python3
"""T-082: tune C3 (one parameter set for all targets) on logged states.

Optuna (TPE) over C3's weights and ADMM settings.  Objective: mean over logged
states of (best C3 gain) / (best stroke gain + 2), both predicted by the
reduced model, in percent of the cost of holding still (sc3_offline.py); 1 is
about as good as the stroke catalogue.  The stroke gains are the
baseline config's, so they do not move with the parameters.
Run with an Optuna python, e.g. /home/bibit/logs/sc3_tune/venv/bin/python.

Usage: sc3_tune.py --study <name> --trials 100 [--port 7900]
       sc3_tune.py --study <name> --best 5 [--runs <dirs>]   # score on other runs
       sc3_tune.py --study <name> --export <trial> --suffix _t6   # closed-loop configs, C3 only
"""
import argparse
import os.path as op
import re
import subprocess
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import optuna

import sc3_offline as so

LOG = "/home/bibit/logs/2026/12_23_26"
# C3-only runs of seed 20 and C3-beside-strokes runs of seed 21, all targets.
TUNE = [f"{LOG}/{d:06d}" for d in (19, 13, 14, 12, 32, 30, 31, 29)]
HELD_OUT = [f"{LOG}/{d:06d}" for d in (38, 36, 37, 33, 42, 40, 41, 39)]
TIMES = [1, 2, 3, 5, 8, 12, 18, 25]
OPTIONS = op.join(so.ROOT, "examples/deform/parameters/groove_x3_surf22_noc3_12_c3and3c/elastoplastic_sc3_options.yaml")
BASE = dict(admm_iter=3, rho_scale=3.0, w_Q=45.0, w_G=0.03, w_U=0.26, p_scale=5.0, ee_xy=10.0, ee_vel=5.0,
            g_ee=100.0, g_int=1.0, ratio_ee=400.0, ratio_ground=4.0, ratio_int=1.0, end_on_qp=False, stiffness=8,
            side_depth=0.0, ee_goal=False)
# Trial 80 of study sc3_v2 with a side goal 2 cm past the surface: where study sc3_v3 starts.
START = dict(admm_iter=5, rho_scale=4.2, w_Q=49.9, w_G=0.0147, w_U=0.0169, p_scale=144.0, ee_xy=0.0236, ee_vel=0.0154,
             g_ee=303.0, g_int=0.0511, ratio_ee=10100.0, ratio_ground=0.17, ratio_int=1.12, end_on_qp=True, stiffness=1000,
             side_depth=0.02, ee_goal=False)


def suggest(t):
    f = lambda n, lo, hi: t.suggest_float(n, lo, hi, log=True)
    return dict(admm_iter=t.suggest_int("admm_iter", 2, 15), rho_scale=f("rho_scale", 1.02, 6), w_Q=f("w_Q", 2, 2000),
                w_G=f("w_G", 1e-3, 3), w_U=f("w_U", 1e-2, 10), p_scale=f("p_scale", 0.5, 200), ee_xy=f("ee_xy", 0.01, 100),
                ee_vel=f("ee_vel", 0.01, 50), g_ee=f("g_ee", 1, 3000), g_int=f("g_int", 0.01, 100),
                ratio_ee=f("ratio_ee", 0.1, 1e5), ratio_ground=f("ratio_ground", 0.01, 1e3),
                ratio_int=f("ratio_int", 1e-3, 1e3), end_on_qp=t.suggest_categorical("end_on_qp", [False, True]),
                stiffness=t.suggest_categorical("stiffness", [8, 1000]),
                side_depth=t.suggest_float("side_depth", 0, 0.04),
                ee_goal=t.suggest_categorical("ee_goal", [False, True]))


def rows(key):
    """Lengths of the rows of a list-of-lists option."""
    text = re.search(rf"^{key}: \[(.*?)\]\]", open(OPTIONS).read(), re.S | re.M).group(1)
    text = re.sub(r"#.*", "", text)
    return [len(re.findall(r"\d+", r)) for r in re.findall(r"\[([^\]]*)", text + "]")]


def options(p):
    """yaml lines for a parameter dictionary."""
    # The first four entries of each contact list are the EE-dough contact.
    n = lambda k, ee, rest: f"{k}: " + str([[ee] * 4 + [rest] * (m - 4) for m in rows(k)])
    if p["side_depth"] > 0:
        side = [f"ninth_vertex_side_goal_depth: {p['side_depth']}"]
    else:
        side = []
    slack = int(re.search(r"^g_internal_slack: \[(.*?)\]", open(OPTIONS).read(), re.S | re.M).group(1).count("1"))
    lines = [f"admm_iter: {p['admm_iter']}", f"rho_scale: {p['rho_scale']}", f"w_Q: {p['w_Q']}", f"w_G: {p['w_G']}",
             f"w_U: {p['w_U']}", f"ninth_vertex_cost_scale: {p['p_scale']}",
             f"end_on_qp_step: {str(p['end_on_qp']).lower()}",
             "c3_osqp_settings_file: examples/deform/parameters/c3_osqp_4000.yaml",
             f"ee_target_touches_target: {str(p['ee_goal']).lower()}",
             # The common EE goal is above the dough, so its z must not count.
             "q_vector: " + str([p["ee_xy"]] * 2 + [p["ee_xy"] if p["ee_goal"] else 0.01] + [200] * 27 + [p["ee_vel"]] * 3 + [0.05] * 27),
             n("g_eta_list", p["g_ee"], 1), n("u_lambda_list", p["ratio_ee"], p["ratio_ground"])]
    for part, m in (("slack", slack), ("sigma", 2 * slack)):
        lines += [f"g_internal_{part}: {[p['g_int']] * m}", f"g_eta_internal_{part}: {[p['g_int']] * m}",
                  f"u_internal_{part}: {[p['ratio_int']] * m}"]
    return lines + side


def evaluate(p, runs, port, jobs=8):
    with ThreadPoolExecutor(jobs) as pool:
        out = pool.map(lambda j: so.replay(j[1], "_c3and3c", options(p), TIMES, port + 2 * j[0], threads=3,
                                             model_opts=model_options(p)), enumerate(runs))
        return {(run, round(r[0], 1)): r for run, (_, rs) in zip(runs, out) for r in rs}


def model_options(p):
    return [f"sim_to_control_stiffness_multiplier: {float(p['stiffness'])}"]


def export(p, suffix):
    """parameters/<target>_surf22_noc3_12_c3only3c<suffix> for the four moved targets."""
    for t in ("flat75x3", "groove_x3", "cross_y3", "bowl_xy25"):
        src = f"{t}_surf22_noc3_12_c3only3c"
        cmd = ["python3", op.join(so.HERE, "make_config.py"), src, src + suffix]
        cmd += [x for o in options(p) for x in ("--opt", o)] + [x for o in model_options(p) for x in ("--model-opt", o)]
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
        print(src + suffix)


def score(res, ref):
    keys = [k for k in ref if k in res]
    if len(keys) < 0.8 * len(ref):
        return 0.0
    return float(np.mean([res[k][2] / (ref[k][3] + 2) for k in keys]))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--study", required=True)
    ap.add_argument("--trials", type=int, default=0)
    ap.add_argument("--port", type=int, default=7900)
    ap.add_argument("--best", type=int, default=0)
    ap.add_argument("--export", type=int)
    ap.add_argument("--suffix", default="_tuned")
    ap.add_argument("--jobs", type=int, default=8, help="runs replayed at once, about 1.7 cores each")
    ap.add_argument("--runs", nargs="+", default=HELD_OUT)
    a = ap.parse_args()
    study = optuna.create_study(study_name=a.study, direction="maximize", load_if_exists=True,
                                storage="sqlite:////home/bibit/logs/sc3_tune/optuna.db",
                                sampler=optuna.samplers.TPESampler(multivariate=True, group=True, constant_liar=True, n_startup_trials=30))
    if a.export is not None:
        export({**BASE, **study.trials[a.export].params}, a.suffix)
        return
    if a.trials:
        for t in study.get_trials(states=[optuna.trial.TrialState.RUNNING]):  # of a stopped run
            study.tell(t.number, state=optuna.trial.TrialState.FAIL)
        ref = evaluate(BASE, TUNE, a.port, a.jobs)
        print("baseline", len(ref), "states", round(score(ref, ref), 3), flush=True)
        if not study.trials:
            study.enqueue_trial(BASE)
            study.enqueue_trial(START)
            study.enqueue_trial({**START, "ee_goal": True, "ee_xy": 10.0})

        def objective(t):
            res = evaluate(suggest(t), TUNE, a.port, a.jobs)
            t.set_user_attr("gain", float(np.mean([r[2] for r in res.values()])) if res else 0.0)
            return score(res, ref)
        study.optimize(objective, n_trials=a.trials, catch=(Exception,))
    if a.best:
        ref = evaluate(BASE, a.runs, a.port, a.jobs)
        print(f"baseline on these runs: {score(ref, ref):.3f}; C3 {np.mean([r[2] for r in ref.values()]):.2f} % and "
              f"strokes {np.mean([r[3] for r in ref.values()]):.2f} % of the hold cost, {len(ref)} states")
        done = sorted((t for t in study.trials if t.value is not None), key=lambda t: -t.value)[:a.best]
        for t in done:
            res = evaluate({**BASE, **t.params}, a.runs, a.port, a.jobs)
            print(f"trial {t.number}: tuned on {t.value:.3f}, here {score(res, ref):.3f}, "
                  f"C3 {np.mean([r[2] for r in res.values()]):.2f} %, "
                  f"strokes (must not move) {np.mean([r[3] for r in res.values()]):.2f} %  "
                  + " ".join(f"{k}={v:.3g}" for k, v in t.params.items()), flush=True)


if __name__ == "__main__":
    main()
