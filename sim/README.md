# MuJoCo simulation of the Unitree Go2 (controller tests)

```bash
python3 -m venv sim/.venv && sim/.venv/bin/pip install mujoco numpy torch osqp scipy matplotlib tqdm gymnasium imageio-ffmpeg pillow
sim/setup_third_party.sh                 # clones controllers at pinned commits + policies (git-ignored)
sim/.venv/bin/python sim/run_rl_policy.py --cmd 0.5 0 0     # RL (DNN) policy
sim/.venv/bin/python sim/run_wbc.py 6 0.5                   # QP whole-body controller, trot
sim/.venv/bin/python sim/run_stack.py flat|course|yaw|lateral   # foothold planner + gait + MPC + WBC
```
Model: `assets/unitree_go2` (MuJoCo Menagerie @526cc49, BSD-3). All runs headless, MuJoCo 4.1.0.

## Results (Dec 2026, this container)

| Controller | Source | Result |
|---|---|---|
| RL policy `robot_lab` | fan-ziqi/rl_sar | Stands (cmd 0). vx=0.5 -> 0.42 m/s but heading drifts (+72 deg in 10 s); wz gain low (~9 deg/s for wz=1); small commands fall in a deadzone. Trained in Isaac Lab on another model: sim2sim gap. |
| QP WBC (trot) | benaziel/quadruped_wbc | vx=0.5: 3.23 m in 6 s, tilt 1.6 deg, 0 QP failures. Needs 1-line patch for MuJoCo 4 (done by setup script). Its `test_wbc.py` is stale, `main.py` is current. |
| Planner + gait + MPC + WBC | vedmunj-iitb/quadruped-locomotion-mujoco | 69/69 tests pass. Flat 0.3->0.6 m/s: 4.14 m, no fall. wz=0.5: 0.47 rad/s. vy=0.2: 0.23 m/s. Course (gaps/step/ramp/potholes): 3.74 m, no fall. MPC 2-3 ms, WBC 0.5 ms; faster than real time. Accepts (vx, vy, wz) = Nav2 cmd_vel. |

Not tried (need ROS2 / unitree_sdk2 build): unitreerobotics/unitree_mujoco (SDK bridge, same API as the real robot),
legubiao/quadruped_ros2_control (OCS2 NMPC+WBC, RL controller), iit-DLSLab/Quadruped-PyMPC (pixi, acados, pinocchio).

## Chosen controller: planner + gait + MPC + WBC (`go2_sim.py`)

Lightest and most robust of the three (pure Python, ~2x faster than real time on one core, no ROS/torch needed at runtime).
`Go2Sim` wraps it with a Nav2-style interface: `set_cmd_vel(vx, vy, wz)`, `advance(dt)`, `pose()`, `body_vel()`.

Robustness (`test_robustness.py`: random piecewise-constant commands, 20% stops, vx in [-0.3,0.6], vy +-0.3, wz +-0.8, 60 s):
- raw controller: 3/5 seeds fell (vx=0.6 alone falls at 5 s; abrupt sign flips / starts from standstill with diagonal commands);
- with the wrapper's envelope clip (vx<=0.35, vx>=-0.3, |vy|<=0.3, |wz|<=0.8, |wz|<=0.4 above vx 0.25), command ramp
  (0.4 m/s^2, 0.8 rad/s^2) and STAND only after 0.5 s at zero: **8/8 seeds survive 60 s**, max tilt 23 deg, 0 WBC failures.
Tracking fidelity is secondary: the ramp/limits trade tracking accuracy for not falling.
