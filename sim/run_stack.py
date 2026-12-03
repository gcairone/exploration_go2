#!/usr/bin/env python3
"""Headless run of vedmunj-iitb/quadruped-locomotion-mujoco (foothold planner + gait + MPC + WBC).
usage: run_stack.py flat|course|yaw|lateral     (needs setup_third_party.sh)"""
import os, sys, time, pathlib
import numpy as np

REPO = pathlib.Path(__file__).parent / "third_party/quadruped-locomotion-mujoco"
os.chdir(REPO); sys.path.insert(0, str(REPO))
from stack.stack import run_stack, STAND, TROT
from stack.demo import summary, schedule_from, COURSE, FLAT
from footholds.terrain import make_course


def run(name, segs, secs, terrain=None, sched=None):
    t0 = time.time()
    log, ctrl = run_stack(sched or schedule_from(segs), secs, terrain=terrain)
    s = summary(log, ctrl, terrain, segs)
    yaw = np.degrees(np.unwrap(log["rpy"][:, 2]))
    print(f"[{name}] dist={s['distance']:.2f} m fell_at={s['fell_at']} speed={s['speed']:.2f} tilt={s['tilt']:.1f}deg "
          f"yaw_total={yaw[-1] - yaw[0]:.0f}deg y_total={log['pos'][-1, 1] - log['pos'][0, 1]:.2f} "
          f"failures={s['failures']} mpc={s['mpc_ms']:.1f}ms wbc={s['wbc_ms']:.2f}ms wall={time.time() - t0:.0f}s")


which = sys.argv[1] if len(sys.argv) > 1 else "flat"
if which == "flat":
    run("flat 0.3->0.6 m/s", FLAT, 11.0)
elif which == "course":
    run("course vx=0.4", COURSE, 11.5, terrain=make_course())
elif which == "yaw":  # holonomic command: vx=0.3 m/s, wz=0.5 rad/s
    run("vx0.3 wz0.5", [(1.0, 0, STAND), (7.0, 0.3, TROT)], 7.0,
        sched=lambda t: (0, 0, 0, STAND) if t < 1 else (0.3, 0, 0.5, TROT))
elif which == "lateral":  # vy=0.2 m/s
    run("vy0.2", [(1.0, 0, STAND), (6.0, 0.2, TROT)], 6.0,
        sched=lambda t: (0, 0, 0, STAND) if t < 1 else (0, 0.2, 0, TROT))
