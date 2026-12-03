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
