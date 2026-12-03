#!/usr/bin/env python3
"""Headless run of benaziel/quadruped_wbc (QP whole-body controller, trot) on the Go2.
usage: run_wbc.py SECONDS VX [trot|pronk] [Z_DES]   (cwd-independent; needs setup_third_party.sh)"""
import os, sys, pathlib
import numpy as np
import mujoco

REPO = pathlib.Path(__file__).parent / "third_party/quadruped_wbc"
os.chdir(REPO); sys.path.insert(0, str(REPO))
from src.robot_state import RobotState
from src.gait import GaitParams, GaitScheduler
from src.foot_planner import FootPlanner
from src.tasks import BaseHeightTask, BaseOrientationTask, BaseLinearVelocityTask, PostureTask, SwingFootTask
from src.wbc import WBC

T = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0
vx = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
gait = sys.argv[3] if len(sys.argv) > 3 else "trot"
zd = float(sys.argv[4]) if len(sys.argv) > 4 else 0.3

model = mujoco.MjModel.from_xml_path("assets/go2/scene.xml"); data = mujoco.MjData(model)
off = [0.0, 0.5, 0.5, 0.0] if gait == "trot" else [0.0] * 4
sched = GaitScheduler(GaitParams(period=0.25, duty_factor=[0.5] * 4, phase_offset=off))
state, wbc = RobotState(model), WBC(model); planner = FootPlanner(sched)
v_des = np.array([vx, 0.0, 0.0]); q_nom = np.array([0.0, 0.9, -1.8] * 4)
mujoco.mj_resetDataKeyframe(model, data, 0); mujoco.mj_forward(model, data)
x0 = data.qpos[:2].copy(); fails = 0; maxtilt = 0.0; minz = 9.0
while data.time < T:
    t = data.time; state.update(data)
    mask = [sched.in_stance(i, t) or (state.feet_in_contact[i] and sched.swing_phase(i, t) > 0.5) for i in range(4)]
    tasks = [BaseHeightTask(z_des=zd, kp=500, kd=50, w=1.0), BaseOrientationTask(kp=500, kd=50, w=1.0),
             BaseLinearVelocityTask(v_des=v_des, kp=10, w=10.0), PostureTask(q_des=q_nom, kp=200, kd=20, w=0.001)]
    for i in range(4):
        if not mask[i]:
            p, v = planner.compute_swing_p_des(state, i, v_des, sched.swing_phase(i, t))
            tasks.append(SwingFootTask(foot_idx=i, p_des=p, v_des=v, kp=400, kd=40, w=10.0))
    r = wbc.compute_qp(state, mask, tasks)
    if r is None: fails += 1
    else: data.ctrl = r.x[wbc.nv + wbc.n_lambda:].copy()
    mujoco.mj_step(model, data)
    maxtilt = max(maxtilt, float(np.degrees(np.arccos(np.clip(data.xmat[1].reshape(3, 3)[2, 2], -1, 1)))))
    minz = min(minz, data.qpos[2])
print(f"gait={gait} T={T}s vx_cmd={vx} z_des={zd} disp_xy={(data.qpos[:2] - x0).round(2)} "
      f"z={data.qpos[2]:.3f} min_z={minz:.3f} max_tilt={maxtilt:.1f}deg qp_fails={fails}")
