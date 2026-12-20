#!/usr/bin/env python3
"""Headless version of thesis-pybullet/scripts/benchmarks.py.

Runs the PTO planner (og.Partial of this OMPL fork) on one benchmark scenario
with the default and the camera-based state sampler, PTO_SEEDS runs each, and
records at every PTO_STEP iterations whether a path tree was found and its
cost (the same benchmark mode the authors used for Fig. 7). PyBullet runs in
DIRECT mode, so the virtual camera uses the CPU TinyRenderer.

Pass criterion (fixed before the first run, door scenario; paper Sec. VI-A:
camera-based sampler reaches 100 % success at ~500, default sampler at ~800):
  (a) the camera-based sampler solves all runs by the last checkpoint, and
  (b) it reaches 100 % no later than the default sampler.
"""
import csv
import math
import os
import sys
import tempfile
import time

import pybullet as p

FRONTEND = os.environ.get("PTO_FRONTEND", "/opt/thesis-pybullet")
SCRIPTS = os.path.join(FRONTEND, "scripts")
ENV_NAME = os.environ.get("PTO_ENV", "door")
SEEDS = int(os.environ.get("PTO_SEEDS", "12"))
ITERS = int(os.environ.get("PTO_ITERS", "1000"))
STEP = int(os.environ.get("PTO_STEP", "50"))
SAMPLERS = os.environ.get("PTO_SAMPLERS", "default,camera").split(",")
OUT = os.environ.get("PTO_OUT") or tempfile.mkdtemp(prefix="pto_demo_")

# The environments load models from "../models/..." and the samplers write
# "./sample_data/" relative to the working directory: run in OUT/work with a
# link OUT/models -> the front end's models, so the image stays read-only.
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, FRONTEND)
os.makedirs(os.path.join(OUT, "work"), exist_ok=True)
if not os.path.exists(os.path.join(OUT, "models")):
    os.symlink(os.path.join(FRONTEND, "models"), os.path.join(OUT, "models"))
os.chdir(os.path.join(OUT, "work"))

import demos  # noqa: E402  (needs the sys.path entries above)
import environments  # noqa: E402

ENVS = {
    "toy": environments.RoombaEnv,
    "door": environments.RoombaDoorEnv,
    "sar": environments.SearchAndRescueSimpleEnv,
    "obs": environments.MobileArmObservationPointEnv,
    "parking": environments.ParkingCornerEnv,
}


def run_one(env, seed, sampler, log_path):
    """One PTO run in benchmark mode; returns costs per checkpoint (inf = unsolved)."""
    sys.stdout.flush()
    saved = os.dup(1)
    with open(log_path, "a") as log:
        os.dup2(log.fileno(), 1)  # the planner and front end print a lot
        try:
            demo = demos.Demo(env, 0, ITERS, 1000, seed=seed, sampler=sampler)
            demo.init_benchmark_mode(0, ITERS, STEP)
            demo.plan()
            costs = list(demo.get_benchmark_results())
        finally:
            sys.stdout.flush()
            os.dup2(saved, 1)
            os.close(saved)
    return costs


def first_full(success_counts):
    for it, n in success_counts:
        if n == SEEDS:
            return it
    return None


def main():
    print(f"[demo] scenario={ENV_NAME} seeds={SEEDS} iterations={ITERS} step={STEP} out={OUT}", flush=True)
    p.connect(p.DIRECT)
    env = ENVS[ENV_NAME]()
    checkpoints = list(range(0, ITERS + 1, STEP))
    summary = {}
    for sampler in SAMPLERS:
        rows = []
        for seed in range(1, SEEDS + 1):
            t0 = time.time()
            costs = run_one(env, seed, sampler, os.path.join(OUT, f"planner_{sampler}.log"))
            dt = time.time() - t0
            rows.append(costs)
            n_solved = sum(1 for c in costs if not math.isinf(c))
            final = costs[-1] if costs else float("inf")
            first = next((checkpoints[i] for i, c in enumerate(costs) if not math.isinf(c)), None)
            print(f"[demo] {sampler:7s} seed {seed:2d}: {len(costs)} checkpoints, first solved at "
                  f"{first}, final cost {final:.3f}, {n_solved} solved checkpoints, {dt:.0f} s", flush=True)
            with open(os.path.join(OUT, f"costs_{sampler}.csv"), "a", newline="") as f:
                csv.writer(f).writerow([seed] + costs)
        n_cp = min(len(r) for r in rows)
        counts = []
        for i in range(n_cp):
            ok = [r[i] for r in rows if not math.isinf(r[i])]
            mean = sum(ok) / len(ok) if ok else float("nan")
            counts.append((checkpoints[i], len(ok)))
            print(f"[demo] {sampler:7s} iter {checkpoints[i]:5d}: success {len(ok):2d}/{SEEDS} "
                  f"mean cost {mean:.3f}", flush=True)
        summary[sampler] = counts

    if {"default", "camera"} <= set(SAMPLERS):
        cam_full = first_full(summary["camera"])
        def_full = first_full(summary["default"])
        last = summary["camera"][-1][0]
        cam_final = summary["camera"][-1][1]
        def_final = summary["default"][-1][1]
        ok_a = cam_full is not None
        ok_b = ok_a and (def_full is None or cam_full <= def_full)
        verdict = "PASS" if ok_a and ok_b else "FAIL"
        print(f"[demo] camera sampler: {cam_final}/{SEEDS} solved at iteration {last}, 100 % first at {cam_full}; "
              f"default sampler: {def_final}/{SEEDS} solved at iteration {last}, 100 % first at {def_full} "
              f"(paper door: camera ~500, default ~800)")
        print(f"[demo] RESULT: {verdict}")
    else:
        print("[demo] RESULT: DONE (single sampler, no criterion)")
    p.disconnect()


if __name__ == "__main__":
    main()
