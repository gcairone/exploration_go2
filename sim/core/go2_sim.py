"""Go2 in MuJoCo driven by (vx, vy, wz) like Nav2's cmd_vel.

Controller: foothold planner + gait + MPC + WBC from vedmunj-iitb/quadruped-locomotion-mujoco
(see setup_third_party.sh). Pure Python, faster than real time on one core.

    sim = Go2Sim()                    # flat ground; world_edit=fn(MjSpec) to add obstacles/walls
    sim.set_cmd_vel(0.3, 0.0, 0.2)    # body-frame m/s, m/s, rad/s
    sim.advance(0.1)                  # seconds of simulated time (physics at 500 Hz)
    x, y, yaw = sim.pose()            # world pose of the base;  vx, vy, wz = sim.body_vel()
"""
import os, sys, pathlib
import numpy as np
import mujoco

_REPO = pathlib.Path(__file__).parents[1] / "third_party/quadruped-locomotion-mujoco"
sys.path.insert(0, str(_REPO))
from common import go2                                   # noqa: E402
from stack.stack import StackController, STAND, TROT     # noqa: E402

DEADBAND = 1e-3
CHUNK = 10             # physics steps (20 ms) per command update
# Command envelope found by probing from standing (vx=0.6 falls alone, with wz=0.8 within 2 s)
VX_MAX, VX_MIN, VY_MAX, WZ_MAX = 0.35, -0.3, 0.3, 0.8
ACC = np.array([0.4, 0.4, 0.8])   # command ramp limits: m/s^2, m/s^2, rad/s^2
STAND_AFTER = 0.5      # seconds at zero command before switching to STAND
WZ_MAX_FAST = 0.4      # yaw-rate limit while vx > VX_FAST
VX_FAST = 0.25


class Go2Sim:
    def __init__(self, world_edit=None, terrain=None, start=(0.0, 0.0, 0.0)):
        edit = terrain.add_to_spec if terrain is not None else None
        if world_edit is not None and edit is not None:
            raise ValueError("pass either world_edit or terrain")
        self.model = go2.load_model(world_edit or edit)
        self.data = mujoco.MjData(self.model)
        self.ctrl = StackController(self.model, terrain=terrain)
        self.ctrl.reset(self.data)
        x, y, yaw = start
        self.data.qpos[0:2] = (x, y)
        self.data.qpos[3:7] = (np.cos(yaw / 2), 0, 0, np.sin(yaw / 2))
        self.ctrl.yaw_des = yaw
        mujoco.mj_forward(self.model, self.data)
        self._nstep = 0
        self.dt = self.model.opt.timestep
        self.cmd = (0.0, 0.0, 0.0)       # latest (limited) request
        self._smooth = np.zeros(3)       # ramped command actually sent to the controller
        self._idle = 1e9                 # time spent at zero command
        self.set_cmd_vel(0, 0, 0)
        self._send()

    @staticmethod
    def limit(vx, vy, wz):
        vx = float(np.clip(vx, VX_MIN, VX_MAX)); vy = float(np.clip(vy, -VY_MAX, VY_MAX))
        wmax = WZ_MAX_FAST if vx > VX_FAST else WZ_MAX
        return vx, vy, float(np.clip(wz, -wmax, wmax))

    def set_cmd_vel(self, vx, vy, wz, limit=True):
        vx, vy, wz = self.limit(vx, vy, wz) if limit else (vx, vy, wz)
        self.cmd = (float(vx), float(vy), float(wz))

    def _send(self):
        moving = np.abs(self._smooth).max() > DEADBAND or np.abs(self.cmd).max() > DEADBAND
        self._idle = 0.0 if moving else self._idle + CHUNK * self.dt
        self.ctrl.command(*self._smooth, STAND if self._idle > STAND_AFTER else TROT)

    def advance(self, seconds):
        n = max(1, int(round(seconds / self.dt)))
        for _ in range(n):
            if self._nstep % CHUNK == 0:   # ramp the command every CHUNK physics steps
                step = ACC * CHUNK * self.dt
                self._smooth += np.clip(np.array(self.cmd) - self._smooth, -step, step)
                self._send()
            self.data.ctrl[:] = self.ctrl.torques(self.data, self.dt)
            mujoco.mj_step(self.model, self.data)
            self._nstep += 1
        return self.data.time

    def pose(self):
        return (*self.data.qpos[:2], float(go2.body_rpy(self.data)[2]))

    def body_vel(self):
        R = go2.rot_z(go2.body_rpy(self.data)[2])
        v = R.T @ self.data.qvel[:3]
        wz = (self.data.xmat[1].reshape(3, 3) @ self.data.qvel[3:6])[2]
        return float(v[0]), float(v[1]), float(wz)

    def tilt_deg(self):
        return float(np.degrees(np.arccos(np.clip(self.data.xmat[1].reshape(3, 3)[2, 2], -1, 1))))
