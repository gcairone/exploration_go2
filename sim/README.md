# Simulation of the Go2 exploration stack

MuJoCo replica of the robot pipeline: the Go2 walks with a model-based controller driven by `/cmd_vel`, a Mid-360 model (real scan pattern, motion distortion, noise, IMU)
feeds FAST-LIO, a ray-traced projector builds the 2D map, Nav2 drives, the `explorer_pkg` nodes pick the frontiers. Ground truth is used only to score the runs.

```
core/        go2_sim.py (controller wrapper), mid360.py (lidar + IMU), world.py (grid mazes), worlds.py (box worlds: rooms, furniture, ceilings)
ros/nodes/   go2_sim_node (robot + sensor), slam_tf_bridge, map_projector_rt, explore_eval (coverage), record_run (video recording)
tools/       make_worlds.py, make_ring_maze.py, check_recording.py, trim_recording.py, render_video.py
config/      FAST-LIO, explorer and Nav2 params (make_nav2_params.py)     explorer_patched/  patched goal_manager
mazes/ worlds/ media/ results/
```

## Setup and run

```bash
python3 -m venv sim/.venv && sim/.venv/bin/pip install mujoco numpy scipy osqp matplotlib pillow
sim/setup_third_party.sh && sim/setup_ros.sh        # controller, scan pattern, FAST-LIO; ROS2 Humble (RoboStack) in /opt/mm
cd sim && RTF=0.85 EXPLORER_PKG=$PWD/explorer_patched NAV2_PARAMS=$PWD/config/nav2_sim_rpp.yaml RECORD=1 REC_ARGS="2.0 0.1 -3,25,-10.5,9.5" \
  ./explore_run.sh $PWD/worlds/warehouse.json 0 0 56 1800 /tmp/wh          # world | maze.txt START_ROW START_COL; map size, timeout, output prefix
.venv/bin/python tools/check_recording.py /tmp/wh.rec.npz worlds/warehouse.json   # always before rendering
.venv/bin/python tools/render_video.py /tmp/wh.rec.npz /tmp/frames --name warehouse  # mazes: --zcut 1.4
```
Without `EXPLORER_PKG` the unmodified nodes from `ros2_ws/src/explorer_pkg` run. Mazes use `config/nav2_sim_lrad17.yaml`.

## Results (`coverage_strict`: share of the cells >= 0.3 m from obstacles that end up mapped free)

| environment | configuration | result |
|---|---|---|
| offices | patched `goal_manager`, Nav2 RPP | 97.2 % in 928 s, 179 m (a second run: 97.4 %) |
| warehouse | same | 98.6 % in 531 s, 76 m |
| apartments | same | 98.1 % in 696 s, 110 m |
| ring maze | patched `goal_manager`, local radius 0.17 | 4 of 5 runs >= 96 % (video run: 98.1 % in 724 s), 1 stuck |
| ring maze | unmodified nodes | 1 of 2 runs 95 %, 1 stuck at 43 % |

Series in `results/`, videos in `media/`. Earlier variants in offices (robot Nav2 params, DWB with shim or lateral motion, 1.2 m doors) stayed at 30-40 % (`results/explore_offices_variants_r1-r7.json`).

## Findings

- **Projector**: the robot's C++ projector marks free space only from floor hits, which the Mid-360 sees beyond ~3 m: most of the map stays unknown and Nav2 finds no path.
  The ray-traced one (`map_projector_rt.py`) fixes that; 15 cm walls also need its last-cell rule and the slower decay of occupied cells, or they get holes.
- **`goal_manager`**: after an abort it only retries candidate 1 or 2, never detects the end of the exploration, waits for two equal candidate counts before the first goal
  and resends a reached goal whose frontier does not clear. The patched copy blacklists failed goals, cancels after 25 s without progress and backs away from walls.
- **Nav2**: DWB cuts corners and wedges the 0.7 m body in doors (the robot config has no reverse or lateral motion). Regulated Pure Pursuit with a 0.38 m global radius fixed it; doors need >= 1.5 m.
- **SLAM**: FAST-LIO has no loop closure. Maps drift by 0.2-0.5 m per run, rooms seen again after ~10 min get doubled walls, and long runs degrade (z jump after ~750 s in the ring maze).
- **Variance**: identical runs can end differently. Quote counts (n of m), not one run.
- **Real time**: 4 cores; the robot and lidar alone take ~0.75 s per simulated second, so runs use `RTF=0.85`.
