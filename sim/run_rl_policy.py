#!/usr/bin/env python3
"""Run a pretrained Go2 RL locomotion policy (rl_sar / robot_lab, TorchScript) in MuJoCo.

Policy obs (45): ang_vel*0.25, projected gravity, cmd(vx,vy,wz), q-q0, dq*0.05, last_action
Action: q_target = q0 + scale*a (hip 0.125, thigh/calf 0.25); PD torque kp=20, kd=0.5,
clip 23.5 Nm, policy @ 50 Hz, PD @ 200 Hz.
Policy joint order is FR,FL,RR,RL; the menagerie model is FL,FR,RL,RR -> mapped by name.
"""
import argparse
import pathlib

import mujoco
import numpy as np
import torch

ROOT = pathlib.Path(__file__).parent
POLICY_JOINTS = [f"{leg}_{j}_joint" for leg in ("FR", "FL", "RR", "RL") for j in ("hip", "thigh", "calf")]
Q0 = np.tile([0.0, 0.8, -1.5], 4)
SCALE = np.tile([0.125, 0.25, 0.25], 4)
KP, KD, TLIM = 20.0, 0.5, 23.5
DT_CTRL, DECIM = 0.005, 4


def yaw_of(d):
    R = d.xmat[1].reshape(3, 3)
    return float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default=str(ROOT / "policies/go2_robot_lab.pt"))
    ap.add_argument("--scene", default=str(ROOT / "assets/unitree_go2/scene.xml"))
    ap.add_argument("--cmd", type=float, nargs=3, default=[0.5, 0.0, 0.0], help="vx vy wz")
    ap.add_argument("--seconds", type=float, default=10)
    ap.add_argument("--viewer", action="store_true")
    a = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(a.scene)
    m.opt.timestep = DT_CTRL
    d = mujoco.MjData(m)
    jid = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in POLICY_JOINTS]
    qadr = np.array([m.jnt_qposadr[j] for j in jid])
    dadr = np.array([m.jnt_dofadr[j] for j in jid])
    act = np.array([int(np.where(m.actuator_trnid[:, 0] == j)[0][0]) for j in jid])
    pol = torch.jit.load(a.policy, map_location="cpu").eval()

    d.qpos[:7] = [0, 0, 0.30, 1, 0, 0, 0]
    d.qpos[qadr] = Q0
    mujoco.mj_forward(m, d)
    last = np.zeros(12)
    cmd = np.array(a.cmd)

    def obs():
        R = d.xmat[1].reshape(3, 3)  # body -> world
        w_body = d.qvel[3:6]         # free-joint angular velocity is in the body frame
        g = R.T @ np.array([0, 0, -1.0])
        return np.concatenate([w_body * 0.25, g, cmd, d.qpos[qadr] - Q0,
                               d.qvel[dadr] * 0.05, last]).astype(np.float32)

    viewer = None
    if a.viewer:
        from mujoco import viewer as mjv
        viewer = mjv.launch_passive(m, d)

    n = int(a.seconds / (DT_CTRL * DECIM))
    x0 = d.qpos[:2].copy()
    yaw0 = yaw_of(d)
    vb = []
    minz, maxtilt = 9.0, 0.0
    for _ in range(n):
        with torch.no_grad():
            out = pol(torch.from_numpy(obs())[None])[0].numpy()
        last = np.clip(out, -100, 100)
        tgt = Q0 + SCALE * last
        for _ in range(DECIM):
            tau = KP * (tgt - d.qpos[qadr]) - KD * d.qvel[dadr]
            d.ctrl[act] = np.clip(tau, -TLIM, TLIM)
            mujoco.mj_step(m, d)
        up_z = d.xmat[1].reshape(3, 3)[2, 2]  # world-z component of body-z axis
        maxtilt = max(maxtilt, float(np.degrees(np.arccos(np.clip(up_z, -1, 1)))))
        minz = min(minz, d.qpos[2])
        vb.append(d.xmat[1].reshape(3, 3).T @ d.qvel[:3])
        if viewer:
            viewer.sync()
    print(f"t={a.seconds}s cmd={cmd} -> disp_xy={(d.qpos[:2] - x0).round(2)} "
          f"yaw_change={yaw_of(d) - yaw0:.1f}deg v_body(mean last half)={np.mean(vb[len(vb)//2:], axis=0).round(2)} "
          f"z={d.qpos[2]:.3f} min_z={minz:.3f} max_tilt={maxtilt:.1f}deg")


if __name__ == "__main__":
    main()
