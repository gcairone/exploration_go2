#!/usr/bin/env python3
"""Random piecewise-constant cmd_vel (incl. stops/reversals) for N seconds, several seeds."""
import sys, time
import numpy as np
from go2_sim import Go2Sim

secs = float(sys.argv[1]) if len(sys.argv) > 1 else 60
seeds = [int(s) for s in sys.argv[2:]] or [0, 1, 2]
for seed in seeds:
    rng = np.random.default_rng(seed); sim = Go2Sim(); t0 = time.time()
    maxtilt = 0.0; fell = None; path = 0.0; last = np.array(sim.pose()[:2])
    while sim.data.time < secs and fell is None:
        if rng.random() < 0.2: cmd = (0.0, 0.0, 0.0)
        else: cmd = (rng.uniform(-0.3, 0.6), rng.uniform(-0.3, 0.3), rng.uniform(-0.8, 0.8))
        sim.set_cmd_vel(*cmd)
        for _ in range(int(rng.uniform(2, 4) / 0.1)):
            sim.advance(0.1); maxtilt = max(maxtilt, sim.tilt_deg())
            p = np.array(sim.pose()[:2]); path += np.linalg.norm(p - last); last = p
            if sim.tilt_deg() > 30 or sim.data.qpos[2] < 0.15: fell = sim.data.time; break
    print(f"seed={seed} sim_t={sim.data.time:.0f}s fell_at={fell} max_tilt={maxtilt:.1f}deg path={path:.1f}m "
          f"wbc_fail={sim.ctrl.wbc.failures} wall={time.time()-t0:.0f}s", flush=True)
