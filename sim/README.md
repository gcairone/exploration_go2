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

## Sensors for the full-pipeline test (`mid360.py`, `world.py`)

- `world.py`: MuJoCo maze built from `share/maze_creator/maze.txt` (same geometry as the Gazebo generator). Start the robot >= 1 cell from walls.
- `mid360.py`: Livox Mid-360 as MuJoCo ray casting (`mj_multiRay`) with the real non-repetitive scan pattern
  (`livox_laser_simulation/scan_mode/mid360.csv`, FOV +52/-7 deg, 200 kpts/s, 10 Hz), cast in 5 ms packets from the
  sensor pose at that instant -> physical motion distortion; per-point time offset like a Livox driver. Post-processing:
  range noise (2 cm + 0.05 cm/m), angular jitter, min/max range, grazing-angle and random dropout, intensity.
  IMU (ICM-40609 class, 200 Hz): MuJoCo accelerometer/gyro at the sensor site + white noise + bias random walk.
  Default mount: top-centre of the back, (0, 0, 0.10) m from `base`, level (`LidarCfg.pos/rpy`). Robot geoms are invisible to the rays.
- `check_lidar.py` -> `media/lidar_check.png`. Measured: standing |acc| = 9.818 m/s^2 (noise 6 mm/s^2); trotting IMU peaks 41 m/s^2,
  gyro rms 1 rad/s; outer wall face reconstructed at 5.744 m vs 5.750 m true (sigma 3.3 cm); ~16.7k pts/scan (rest: no hit, open sky);
  ~1 s of simulation per 0.9 s wall (lidar + robot, one core).
- Not modelled: mixed pixels at depth edges, multi-return, material reflectivity, rain/dust, lidar-IMU time offset.

## ROS2 + FAST-LIO (`setup_ros.sh`, `ros_run.sh`)

ROS2 **Humble** from RoboStack (conda, ~5 GB in `/opt/mm`), with Nav2, PCL, rviz2, colcon. Foxy is not installable here
(Ubuntu 24.04; RoboStack has no Foxy). FAST-LIO has no prebuilt package anywhere, so `Ericsii/FAST_LIO_ROS2` is cloned at a
pinned commit and compiled with colcon (~1 min). It needs the `livox_ros_driver2` message type: `ros/livox_ros_driver2` is a
message-only stand-in (MIT, same CustomMsg/CustomPoint as Livox's driver) so no SDK or hardware is needed. Run `ros_run.sh <cmd>`.
Cloud environment note: the session is on the `exploration_go2` environment (allows packages.ros.org); the conda route works without it.

## Full simulated pipeline: one node + FAST-LIO (`launch/sim_slam.launch.py`)

```bash
sim/setup_third_party.sh && sim/setup_ros.sh                       # once
sim/ros_run.sh ros2 launch sim/launch/sim_slam.launch.py rtf:=1.0  # simulator node + FAST-LIO (sim time)
sim/ros_run.sh ros2 run teleop_twist_keyboard teleop_twist_keyboard   # drive it (needs a TTY), or publish /cmd_vel
sim/ros_run.sh python sim/ros/nodes/teleop_eval.py out.npz maze_loop  # scripted operator + recording
sim/.venv/bin/python sim/analyze_slam.py out.npz out.png           # ATE + map
```
`ros/nodes/go2_sim_node.py` behaves like the physical robot (physics + gait/MPC/WBC torque control + Mid-360/IMU models in ONE node):
sub `/cmd_vel`; pub `/livox/lidar` (CustomMsg, 10 Hz, written as raw CDR: 0.7 ms vs 190 ms for the object API), `/livox/imu` (200 Hz, in g like
the Livox driver), `/clock`, `/tf_static` (base_link -> livox_frame), `/ground_truth/odom` (evaluation only). Python is enough:
~1.2x real time on one core, so `rtf:=1.0` paces to wall clock; `rtf:=0` runs free. FAST-LIO config: `config/fastlio_mid360_sim.yaml`
(IMU and lidar share the sensor frame, so zero extrinsic; blind 0.2 m).

Teleoperated 75 s route in the maze (16 m, with a 2.4 m excursion up a side corridor), FAST-LIO vs ground truth:

| World | ATE rmse | max | z drift | note |
|---|---|---|---|---|
| walls only, no ceiling | 1.75 m | 3.85 m | -4.5 m | **diverged**: floor is seen only beyond 3.3 m, so z is unobservable (xy and attitude were fine) |
| walls 2.4 m + ceiling | **0.060 m** | 0.21 m | -0.18 m | final drift 0.2 cm; map in `media/slam_run2.png` |

The Mid-360 on a quadruped needs a ceiling (or visible floor) for z: expect the same on the real robot in open-top or very large spaces.
