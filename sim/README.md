# MuJoCo simulation of the Go2 exploration stack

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

- `world.py`: MuJoCo maze built from `sim/mazes/maze.txt` (same geometry as the Gazebo generator). Start the robot >= 1 cell from walls.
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

## 3D SLAM map -> 2D navigable map (`ros/nodes/map_projector_rt.py`, `launch/...projector:=ref|rt`)

Nav2 uses `/projected_map` as its only obstacle source (static layer, global and local costmap). Two projectors were compared on the same
FAST-LIO run (maze, ceiling, 75 s teleop; scored against the true maze with `analyze_map.py`):

| Projector | known cells near path | traversable cells mapped free | occupied precision | false obstacles in free space |
|---|---|---|---|---|
| `explorer_pkg/map_projector_bayesian.cpp`, sparse `/cloud_registered` (FAST-LIO default) | 494 | 1.1 % | - | - |
| same, `dense_publish_en: true` | | **20.6 %** (79.4 % unknown) | 85 % | 0 |
| `map_projector_rt.py` (ray traced, log-odds) | | **100 %** | **95.2 %** (72 % of wall boundary recovered) | 0.0 % |

Why the original projector leaves most space unknown with the Mid-360: free space is inferred only from points below `z_min` (floor hits), without
ray tracing; the level Mid-360 (0.4 m high, scan from +52 deg to -7 deg) sees the floor only beyond ~3.3 m, and FAST-LIO publishes only ~200 points per
scan on `/cloud_registered` unless `dense_publish_en: true`. With `allow_unknown: false` (Navfn) that gives no path. `map_projector_rt.py` casts a ray from the
sensor through every point (floor point = free up to it, obstacle-band point = occupied at its end) and takes the ground height from the low-passed
sensor z, so it does not depend on seeing the floor. Images: `media/rt_views.png` (cloud + map, ray traced), `media/ref_dense_views.png`, `media/map_ref_dense.png`.
Two later changes to `map_projector_rt.py` (found in the box worlds, where walls are 15 cm thick): a ray no longer marks free the cell just before its end point (at 0.1 m that cell is often the wall itself, seen at a grazing angle), and a cell already occupied loses free evidence 4x slower (`occupied_free_scale: 0.25`). Without them rays passing close to a thin wall, plus the SLAM yaw noise, wore it away and opened gaps in it in the 2D map.
The unmodified user projector can be built for comparison with `ros/map_projector_ref` (the explorer_pkg `package.xml` exports `ament_python`, so colcon
does not build its C++ node by itself).

## Nav2 on the simulated robot (`launch/nav2_sim.launch.py`, `nav_eval.sh`)

```bash
sim/ros_run.sh ros2 launch sim/launch/sim_slam.launch.py projector:=rt   # robot + SLAM + 2D map
sim/ros_run.sh ros2 launch sim/launch/nav2_sim.launch.py                 # Nav2 (DWB + Navfn A*, velocity smoother -> /cmd_vel)
sim/ros_run.sh python sim/ros/nodes/nav_goals_test.py out.json           # goals in maze coordinates; GT used only for scoring
sim/nav_eval.sh radius out_dir 12        # whole evaluation: mapping lap + 12 random valid goals + invalid goals
```
TF: `map -> odom` identity (FAST-LIO has no loop closure), `odom -> base_link` from `/Odometry` (`slam_tf_bridge.py`). Params are generated from Humble's
defaults by `config/make_nav2_params.py [radius|footprint]`; defaults follow `share/nav2_params_robot.yaml`
(robot_radius 0.22, inflation 0.35, cost scaling 3.0; DWB 0.25 m/s, 0.8 rad/s; goal tolerance 0.15 m).

| Costmap model | valid goals reached (12) | final error | closest approach to a wall | invalid goals (inside wall, outside maze, beyond map) |
|---|---|---|---|---|
| circle r = 0.22 m, inflation 0.35 (**default**) | **12 / 12** | 0.055 - 0.155 m | 0.285 m | 3 / 3 aborted cleanly, no hang, no contact (>= 0.35 m) |
| Go2 rectangle 0.70 x 0.32 m, inflation 0.45 | 9 / 12 | up to 0.24 m | 0.169 m | 3 / 3 aborted |

(`results/nav_eval_*.json`; image of the costmaps after the run: `media/costmaps_nav_ok.png`.)

What broke on the way (and what it means for the real robot):
* **A bug of mine:** two `map -> *` static transforms sent in two `sendTransform` calls: with rclpy Humble a late subscriber to the latched `/tf_static` only gets the last one, so Nav2 saw `map` and `base_link` as unconnected trees. Now sent in one list.
* **Margins in the 1 m corridors are thin.** With robot_radius 0.25 / inflation 0.40 / scaling 4.0 the first goals were reached, but after turning around in place at the corridor end
  the quadruped had drifted 0.2 m sideways, ended inside the inscribed zone, and from there Navfn fails ("Failed to create a plan from potential when a legal potential was found")
  and DWB reports "Trajectory Hits Obstacle" for all 419 samples: the robot stays stuck, the recovery behaviours cannot free it (`media/costmaps_stuck_B.png` shows the same state for the
  rectangular footprint). With 0.22 / 0.35 it never happened in 12 goals; the margin is ~3 cm, so on the real robot keep corridors > 1 m or the radius at 0.22.
* **Rectangle footprint is worse than a circle here:** Navfn checks only the centre-point cost while DWB checks the whole footprint, so the global plan can go through gaps the local planner then refuses.
* `Navfn tolerance: 0.3` makes a goal inside or against a wall end up beside the wall (in the high-cost zone) instead of being rejected; the exploration goal manager should
  therefore pick goals with some clearance (frontiers next to unknown space are fine).
* The simulation, FAST-LIO and Nav2 share 4 cores here (load ~4.5): planner/controller log "missed rate" warnings; this is a property of the container, not of the stack.

## Large loops: drift and map consistency (`mazes/ring.txt`, `make_ring_maze.py`, `analyze_loop.py`)

26 x 18 m maze, 2 m wide corridors: an outer rectangular ring plus a middle corridor (two loops), with 1-cell pillars on alternating sides so the
lidar is not left with featureless straight corridors; ceiling as before. Start in the bottom corridor. Walls are merged into 38 boxes
(`world.merge_walls`), so the lidar ray casting still runs in real time. FAST-LIO has **no loop closure**: what is measured is how far its own persistent map
lets the estimate drift when the robot comes back to a known place.

```bash
python sim/make_ring_maze.py                                   # writes mazes/ring.txt + routes
sim/ros_run.sh ros2 launch sim/launch/sim_slam.launch.py projector:=rt maze:=$PWD/sim/mazes/ring.txt start_row:=32.5 start_col:=6 map_size:=60
sim/ros_run.sh python sim/ros/nodes/teleop_eval.py run.npz sim/mazes/ring_route.json     # scripted operator, 2 outer laps + lower loop
sim/ros_run.sh python sim/ros/nodes/nav_laps.py run.npz sim/mazes/ring_route_nav.json 5  # same with Nav2 goals every <= 5 m (Nav2 running)
sim/ros_run.sh python3 sim/analyze_loop.py run.npz sim/mazes/ring_route.json out.png     # drift at each return to the start area
sim/.venv/bin/python sim/analyze_map.py run.npz out.png sim/mazes/ring.txt 3.0 -16.25 --align
```
(`map_size` matters: the projector grid is centred on the SLAM start frame, the default 40 m cut off the east part of this maze.)

| Run | distance | closures (error vs ground truth, no alignment) | max z error | max yaw error | map precision (as built / best rigid shift) | false obstacles |
|---|---|---|---|---|---|---|
| scripted operator, 2 outer laps + lower loop (`media/ring_drift.png`) | 216 m | 0.28 m @ 77 m, 0.19 m @ 154 m, 0.07 m @ 216 m | 0.52 m | 5.2 deg | 65.7 % (grid clipped at x = 23 m) | 13.0 % |
| **Nav2**, 1 outer lap + lower loop, 32 goals, 0 failed (`media/ring_nav_drift.png`, `media/ring_nav_map.png`) | 138 m | 0.28 m @ 77 m, 0.10 m @ 138 m | 0.30 m | 7.2 deg | 67.6 % / **99.9 %** (shift dx -0.15, dy +0.20 m) | 12.7 % / **0.0 %** |

* **No cumulative drift:** the position error rises to ~0.3 m in the first 15-20 m of the first straight corridor and then stays flat; every return to the known start area *reduces* it
  (the persistent ikd-tree map acts as an implicit relocalisation). So the map is rigidly offset from the true frame by ~0.25 m, not bent: after the best rigid shift 99.9 % of the occupied cells are within 15 cm of a true wall,
  no doubled walls, 82 % of the wall boundary recovered. Nav2 does not care about the offset (the frame is self-consistent).
* The raw "precision" in the table is low only because of that offset (and, for the first run, the clipped grid): use `--align` to judge consistency.
* Nav2 needs intermediate goals: with `allow_unknown: false` a goal beyond the mapped area (projector range 12 m) cannot be planned, so route segments are cut every <= 5 m (`nav_laps.py`).
* Caveat: this is a simulated IMU with ICM-40609-class noise and no calibration error; the real robot will drift more (extrinsics, time offset, walking vibrations). A 138-216 m route with 3 closures is
  not yet a case where a loop closure module is needed; it would be for longer routes or poorer geometry (long featureless corridors).

## Real-time performance (4-core container)

Whole stack (simulator node + FAST-LIO + projector + Nav2) on the 26 x 18 m maze, `rtf:=1.0`: 610 s of simulation took 610 s of wall clock (RTF 1.000, slowest 5 s window 0.98), 6153 scans, 2 "missed rate" warnings from Nav2 in the whole run.
Headroom, free running (`rtf:=0`, FAST-LIO + projector, no Nav2): RTF 1.67; the simulator node is the limit (1 core at 100 %: physics + gait/MPC/WBC + 16.7 k lidar rays per scan), FAST-LIO ~29 % and the projector ~29 % of a core.
`rtf:=0` / `start_row:=32` are accepted now (they arrive as ints; the node used to crash on them).

## Closed-loop exploration with `explorer_pkg` (`explore_run.sh`, `ros/nodes/explore_eval.py`)

`frontier_scanner` + `goal_manager` run **from the unmodified source tree** (`ros2_ws/src/explorer_pkg`, no colcon build needed) on top of sim + FAST-LIO + ray-traced projector + Nav2,
starting from an unexplored maze; `config/explorer_sim.yaml` is the repo's `explorator_params.yaml` with only `map_topic: /projected_map` and `robot_frame: base_link` changed.
`explore_eval.py` is a passive evaluator (coverage of the true traversable area = cells >= 0.3 m from walls, distance, goal outcomes).
`coverage` allows 1 cell of tolerance, `coverage_strict` none; the first runs (rows 1-7 below) used a 3-cell (0.3 m) tolerance and stopped at 99 %, which overstates it. The evaluator now stops at **strict** coverage >= 98.5 %, at the timeout, or after 90 s without `/frontiers`.

```bash
sim/explore_run.sh MAZE.txt START_ROW START_COL MAP_SIZE_M TIMEOUT_S OUT_PREFIX
#   env: EXPLORER_PARAMS=config/explorer_sim_thr80.yaml  NAV2_PARAMS=config/nav2_sim_res05.yaml  MAP_RES=0.05  EXPLORER_PKG=$PWD/sim/explorer_patched
```

| # | maze | variant | result |
|---|---|---|---|
| 1 | small (1 m corridors) | repo nodes + params, map 0.1 m | **stuck**: 36 goals, 1 ok / 34 aborted, 8.8 m in 900 s, coverage 47 -> 62 % |
| 2 | small | `reduction: dbscan` (eps 3.1, min_pts 7) | no candidate ever published, robot never moves |
| 3 | small | dbscan, min_pts 3 | one goal, then 6-7 isolated frontier cells -> no cluster -> scanner stops publishing; stays at 62 % |
| 4 | small | `occupancy_threshold: 80` | stuck again (22 goals, 1 ok) |
| 5 | small | threshold 80 + map and global costmap at **0.05 m** | **100 %** in 558 s, 28.7 m, 9 goals (4 ok, 4 aborted); map: 99.2 % occupied precision, 0 false obstacles (`media/explore_small_map.png`) |
| 6 | ring 26 x 18 m | repo nodes + params | run 1: 95.3 % strict (99.5 % at 0.3 m tolerance), 443 s, 67.6 m, 21 goals; run 2: **stuck** at 43 % (3 ok / 16 aborted) |
| 7 | ring | patched `goal_manager` (blacklist) | stuck at 64 % (10 ok / 12 aborted) |
| 8 | ring | patched `goal_manager` + local-costmap radius 0.17 (`nav2_sim_lrad17.yaml`) | **4 runs out of 5**: 99.05 % (96.1 % strict) in 418 s / 65 m, 18 ok / 1 aborted; 99.1 % (96.4 % strict) in 567 s / 72 m, 18 ok / 3 aborted (`media/explore_ring_lrad_map.png`); a third one also finished; the video run reached 98.1 % strict at 724 s / 102 m; **run 4 stuck** (killed after 493 s) |

Only one run of each small-maze variant, five of the ring ones with the final recipe: the failures above are not rare, the same configuration (6) both worked and got stuck, and the final recipe (8) is not deterministic either (`results/explore_ring_*.json`; the per-run series were not kept).

What I found in the nodes (they are not modified; the patched copy is `sim/explorer_patched/explorer_pkg/goal_manager.py`, see `diff` against the original):
* **`goal_manager` only ever retries candidate 1 or 2.** Every `/frontier_candidates` message (every ~3 s) sets `index = 0` even while navigating, and each abort does `index += 1`, so after a failure it always sends candidate #2
  (log: 35 x "goal 2/N", 1 x "goal 1/N", never 3+). With `reduction: none` candidates 1 and 2 are adjacent cells, so a failing frontier is retried forever. Patched copy: keep the index while navigating and blacklist failed goals (0.6 m, 120 s).
* **`check_exploration_finished()` is never called**, and `frontier_scanner` stops publishing when there are no frontiers (`publish_empty_results` is commented out), so the manager never learns that exploration is over.
* **False frontiers in wall holes** (cells the lidar did not hit): a free cell next to unknown space behind a wall. Goals there are against a wall and fail.
* **Frontier goals hug unknown obstacles**: they sit on the known/unknown boundary, so an obstacle that appears when the robot arrives (a pillar) lands inside the robot's inscribed radius; DWB then has no valid trajectory and recovery cannot free the robot (the main cause of stalls 1, 4, 6 run 2, 7). A smaller local-costmap radius (0.17 m, still above the Go2 half-width 0.155 m) fixed this in the ring; the global planner keeps 0.22 m.
* **`occupancy_threshold: 20` on the global costmap** means "outside the inflation radius" (costmap values are 0-100 scaled): in 1 m corridors with walls ~0.1 m thick in a 0.1 m map that leaves a single row of cells. `dbscan_min_pts: 7` (cells) is tuned for another map and finds no cluster here.
* Map resolution matters in 1 m corridors: walls 0.1 m "fat" per side leave ~0.36 m for the robot centre; at 0.05 m ~0.46 m (run 5 vs 4).
* `goal_manager` reads `thresh_front` but the yaml has `tresh_front` (typo, default 10 is used).
* Performance is fine: the scanner cycle takes 15-26 ms on 400x400 and ~60 ms on 800x800 cells (pure Python); the per-cell `np.array(costmap)` I expected to be slow only runs for the few frontier cells.

### Video of an exploration run (`record_run.py`, `check_recording.py`, `render_video.py`)

`RECORD=1 REC_ARGS="2.0 0.1" sim/explore_run.sh ...` starts `ros/nodes/record_run.py` next to the run: every 2 s of simulated time it stores the cropped 2D map, the SLAM pose and the frontier points,
and continuously the 3D map = `/cloud_registered` voxelised at 10 cm with the time each voxel was first seen. Then:
```bash
sim/.venv/bin/python sim/check_recording.py REC.npz sim/mazes/ring.txt 3.0 -16.25   # sanity checks (below) -- run this BEFORE rendering (world: REC.npz sim/worlds/NAME.json)
sim/.venv/bin/python sim/trim_recording.py REC.npz TMAX OUT.npz                    # optional: cut the recording
sim/.venv/bin/python sim/render_video.py OUT.npz frames/ --zcut 1.4 --name 'ring maze'   # frames + exploration.mp4; options --az -28 --el 55 (camera), --fps 30, --ss 3
ffmpeg -i frames/exploration.mp4 -vf "setpts=PTS/X,fps=15,scale=800:-1:flags=area,palettegen" pal.png   # gif: X = mp4 length / 5 s, then the same filter + paletteuse, -t 5
```
Both panels use the **same fixed camera** (`--az -28 --el 55`, framed on the final map from the first frame, no orbit): left the accumulated 3D map (hidden above `--zcut` m over the floor: 1.4 for the mazes, 2.1 default for the worlds, so ceilings do not cover the inside; coloured by height, robot + path on the floor),
right the 2D map drawn on the floor plane with the same projection (grey = unknown, white = free, black = occupied, orange = frontiers, robot arrow, trajectory), so the two overlap point by point.
The 2D grid is drawn as a mesh (one quad per cell) at 3x resolution and averaged down: at 1280x640 a 0.1 m cell is ~1.5 px and plain resampling dropped the thin walls.
`media/exploration.mp4` (12 s = 60x real time, 1280x640) and `media/exploration.gif` (4.9 s, 800x400, 15 fps, ~145x) come from the recording in `results/exploration_recording.npz`
(ring maze, patched `goal_manager` + local radius 0.17, 724 s of simulated time, 102 m, 21 of 25 goals reached; strict coverage 98.1 % at the cut, 32 frontier cells left).

Checks on the recording: regular 2 s sampling; no pose jumps; 2D known area and 3D voxel count grow monotonically; voxel first-seen times inside the run; robot inside the 2D window; 3D z range
(0.5-99.5 % of voxels within -1.0..2.6 m); and the wall-height 3D points against the true maze after the best rigid transform: 88 % within 30 cm of a true wall surface (median 10 cm, 90th percentile 30 cm; at 10 cm voxels and
with the SLAM yaw wobbling in turns, walls are ~+-10-20 cm thick in the 3D view).

What the checks caught: the same run continued to 903 s and **degraded after ~750 s** (voxels first seen 750-905 s: median 20 cm, only 62 % within 30 cm, z range -2.0..3.0 m, estimated z jumping from -0.23 to +0.26 m) while the robot was doing recovery behaviours after aborted goals;
it was cut at 725 s, when the map was already complete. An earlier recording stopped at the old 99 % criterion left the bottom corridor half explored, so `explore_eval.py` now stops at **strict** coverage >= 98.5 %
(see the coverage note above). Final recipe (row 8), 5 runs: 4 reached >= 96 % strict coverage, 1 got stuck (`results/explore_ring_patched_manager_lrad017_run4_stuck.json`).

## Indoor worlds with rooms, furniture and ceilings (`worlds.py`, `make_worlds.py`, `worlds/*.json`)

Three 26 x 18 m worlds (same outer rectangle as the ring maze, more rooms), generated by `make_worlds.py` (-> `worlds/*.json`, `media/worlds.png`):
- **offices**: crooked L and U corridors, small offices and nested rooms, an open space with desk clusters, pillars, a cabinet and a partition, kitchenette, meeting room, storage room, sofa, barrier, crate;
- **warehouse**: hall with a 2 x 3 pillar grid, shelving rows, pallets, a machine, two barriers (one at an angle), half of the hall roofed; a diagonal corridor with small offices;
- **apartments**: two flats around an open courtyard, a chamfered corner, a crooked corridor, beds, tables, sofas, low benches (0.5 m, inside the obstacle band).

All boxes and cylinders (walls 3 m, 15 cm thick, doors 1.5 m; furniture as plain volumes, some rotated). The floor is planar. Each room has its own ceiling (2.3-3.0 m) and two rooms per world have none,
so FAST-LIO sees ceilings at different heights and open sky. The JSON format is in `worlds.py`; `go2_sim_node.py` builds the MuJoCo scene from it, `explore_eval.py` takes the ground truth from it,
`check_recording.py` scores the 3D map against it (`explore_run.sh WORLD.json 0 0 ...`: the start pose is in the file).

Ground truth and margins: traversable = cells >= 0.3 m from any geometry in the projector band (0.15-0.9 m above the floor), connected to the start: 330-336 m² per world.
`worlds.margins()` checks there is no hidden pocket: the free area reachable only through passages narrower than 0.9 m is 0.013 / 0.015 / 0.013 m² (offices / warehouse / apartments), i.e. corner slivers.
Doors were 1.2 m at first: too narrow for this pipeline (walls in the 2D map are ~0.1 m fatter per side, plus the inflation), the robot got stuck in most of them.

### Exploration in the worlds

Final configuration:
```bash
cd sim && RTF=0.85 EXPLORER_PKG=$PWD/explorer_patched NAV2_PARAMS=$PWD/config/nav2_sim_rpp.yaml RECORD=1 REC_ARGS="2.0 0.1 -3,25,-10.5,9.5" \
  ./explore_run.sh $PWD/worlds/warehouse.json 0 0 56 1800 /tmp/warehouse      # REC_ARGS: snapshot period, voxel size, 2D crop (m, SLAM frame)
```
- Nav2 `rpp` (`make_nav2_params.py rpp 0.1 nav2_sim_rpp.yaml`): Regulated Pure Pursuit (lookahead 0.3-0.6 m, rotate to heading in place), global costmap radius 0.38 m (the circle a turning Go2 sweeps) + inflation 0.65 m,
  local costmap = the body footprint 0.70 x 0.32 m (collision check of the controller);
- patched `goal_manager`: blacklist of failed goals (1.0 m, 300 s), a stall watchdog (no 0.3 m of progress in 25 s -> cancel + blacklist), an escape manoeuvre after a failed goal
  (2.5 s at 0.15 m/s on `/cmd_vel`, away from mapped obstacles closer than 0.7 m), and reached goals whose frontier is still there are not sent again (0.5 m);
- projector with the two thin-wall fixes above; `RTF=0.85` leaves CPU headroom on 4 cores (lidar + robot alone take ~0.75 s per simulated second).

| world | run | result |
|---|---|---|
| offices | r9 | **97.2 %** strict at 928 s, 179 m, 20 goals (15 reached, 3 aborted, 1 canceled), 1 stall, 2 escapes; stop: no frontiers at 1123 s (`results/explore_offices_run9.json`) |
| warehouse | r1 | **98.6 %** at 531 s, 76 m, 15 goals (10 reached, 4 aborted), 3 escapes; stop: coverage (`results/explore_warehouse_run1.json`; run before the reached-goal rule) |
| apartments | r1 | **98.1 %** at 696 s, 110 m, 21 goals (15 reached, 3 aborted, 2 canceled), 3 stalls, 3 escapes; stop: no frontiers at 826 s (`results/explore_apartments_run1.json`) |

One run per world with this configuration, plus offices r8 (same Nav2 and escape, projector without the hysteresis and no reached-goal rule: 97.4 % strict, 97.3 % at 1175 s). All four finished; that is 4 of 4, not a guarantee:
the maze runs showed that identical runs can still get stuck. The missing 2-3 % was not analysed cell by cell; the few frontier cells left at the end are next to barriers
and furniture (last frames of the videos).

How it got there (offices, doors 1.2 m for r1-r5; each row is **one** run, all stopped by hand once stuck; `results/explore_offices_variants_r1-r7.json`):

| # | Nav2 / manager | result |
|---|---|---|
| r1 | robot params (radius 0.22, inflation 0.35, DWB), local radius 0.17 | 38 % strict at 629 s, stuck |
| r2 | global radius 0.30 + inflation 0.55, local = body footprint (DWB) | 37 % at 528 s |
| r3 | r2 + RotationShimController | 37 % at 352 s; the controller missed its rate much more often (CPU), dropped |
| r4 | r2 + DWB with lateral and backward motion | 30 % at 588 s |
| r5 | r4 + stall watchdog | 39 % at 600 s, 7 cancels |
| r6 | r5, doors 1.5 m | 39 % at 515 s |
| r7 | RPP, global radius 0.38 / inflation 0.65 | 77 % at 1010 s, 12 aborted goals |
| r8 | r7 + escape manoeuvre, lookahead 0.45, projector last-cell fix | **97.4 %** strict, stop: no frontiers (1570 s, 208 m; 97.3 % already at 1175 s) (`results/explore_offices_rpp_escape_run8.json`) |

What the worlds showed (on top of the findings of the maze runs):
* **DWB cuts corners** with a 0.7 m long body: it drives the robot into door frames and wall corners, and the robot's own Nav2 configuration has no backward or lateral motion to get out
  (r1-r6). RPP follows the global path, which keeps 0.38 m from obstacles, and turns in place; that fixed most of it (r7).
* **Rooms with furniture leave shadow frontiers** (unknown cells behind and under tables, between a cabinet and a wall) that are reachable in the costmap but cannot be cleared:
  goals there are reached and the frontier stays, or they fail; the blacklist and the reached-goal rule keep the manager from looping on them. Before that rule the manager sent the same
  reached goal ~260 times within ~15 s of simulated time at the end of r8 (each "succeeded" at once).
* **`goal_manager` start-up**: `process_update` compares the new scores with the previous ones and only goes on when two consecutive messages have the same number of candidates, so the first goal
  can take ~60 s while the map grows quickly.
* **Back and forth**: the information-gain / distance score switches between small nearby frontiers in different rooms; the robot crosses the same corridor several times (see the path in the videos).
* **Map drift**: FAST-LIO has no loop closure. `check_recording.py` fits each 200 s slice of the 3D map (by first-seen time) to the world on its own: warehouse and apartments
  98-100 % of points within 30 cm in every slice, drift 0.20 / 0.23 m; offices r8 92-100 %, drift 0.45 m. **Offices r9 fails the check in one slice** (600-800 s: 72 %): the rooms in the
  north-west were seen again after ~10 min and their walls were added a second time ~0.3-0.4 m off (doubled walls in the 3D map); drift 0.44 m. The video shows that run as it is.

Videos (same renderer as the maze video; mp4 at 60x, gif <= 5 s):

| | |
|---|---|
| `media/explore_offices.gif` | offices r9 up to 940 s (exploration done at 928 s), 15.7 s mp4 |
| `media/explore_warehouse.gif` | warehouse r1, whole run (530 s), 8.8 s mp4 |
| `media/explore_apartments.gif` | apartments r1 up to 720 s (exploration done at 696 s), 12 s mp4 |
