# Frontier-based exploration for a Unitree Go2 quadruped

Autonomous exploration of unknown indoor spaces with a **Unitree Go2 EDU** and a **Livox Mid-360**: lidar-inertial SLAM builds a 3D map,
a projector turns it into a 2D occupancy grid, two custom ROS2 nodes pick frontier goals and **Nav2** drives the robot there,
until nothing is left to explore. Everything is tested end to end in a physics simulation of the robot and its lidar (`sim/`).

<p align="center"><img src="sim/media/exploration.gif" width="800"><br>
<sub>Simulated run in a 26 x 18 m maze (724 s of exploration in 5 s, ~145x): left the 3D map built by FAST-LIO, right the 2D map
seen with the same camera, with the robot, its path and the frontiers (orange).</sub></p>

---

## System architecture

### Hardware
- **Robot:** Unitree Go2 EDU (legged, commanded with planar velocities `vx, vy, wz`)
- **Sensor:** Livox Mid-360 (360 x 59 deg non-repetitive scan, built-in IMU), mounted on the back; the Go2's own L1 lidar is optional
- **Onboard computer:** NVIDIA Jetson (Ubuntu 20.04, ROS2 Foxy)

![Hardware architecture](repo_img/hw_schema.png)

### Software

![Software architecture](repo_img/sw_schema.png)

| Module | Implementation | Output |
|---|---|---|
| SLAM | lidar-inertial SLAM on the Mid-360 (LIO-SAM adaptation on the robot, FAST-LIO in simulation) | pose, registered 3D cloud, 3D map |
| Map projector | 3D cloud -> 2D occupancy grid: points in a height band above the ground are obstacles (`explorer_pkg/src/map_projector_bayesian.cpp`; ray-traced variant `sim/ros/nodes/map_projector_rt.py`) | `/projected_map` |
| Navigation | Nav2 (Navfn A* + DWB), the projected map as static layer (`share/nav2_params_robot.yaml`, `share/bringup_launch.py`) | `/cmd_vel` -> robot API |
| Exploration | `explorer_pkg`: `frontier_scanner` + `goal_manager` | `NavigateToPose` goals |

**Exploration nodes** (`ros2_ws/src/explorer_pkg`, parameters in `config/explorator_params.yaml`):
- `frontier_scanner` finds frontier cells (free cells next to unknown space) on the 2D map, keeps those that are navigable in the global costmap,
  optionally clusters them (DBSCAN) and ranks the candidates by information gain (unknown cells around them) against travel distance;
  it publishes `/frontiers`, `/frontier_candidates` and `/frontier_scores`.
- `goal_manager` is a small state machine (goal choice -> navigating -> wait for update) that sends the best candidate to Nav2,
  falls back to the next one when a goal is aborted and can switch goal when a much better candidate appears (`dynamic`).

![Frontier candidates and scores](repo_img/dbscan_infogain.png)

---

## Simulation (`sim/`)

Not a kinematic stand-in: the simulated robot is the Go2 itself, and the sensor is a model of the Mid-360.
- **Robot:** MuJoCo model of the Go2 (MuJoCo Menagerie) walking with a foothold planner + MPC + whole-body controller, driven by `/cmd_vel` like the real robot.
- **Lidar + IMU:** Mid-360 model on MuJoCo ray casting with the real scan pattern (200 k points/s, motion distortion, range noise, dropouts) and an IMU with noise and bias drift,
  published as the Livox driver does (`/livox/lidar`, `/livox/imu`).
- **Same software as the robot:** FAST-LIO, the 2D projector (ray-traced variant), Nav2 and the `explorer_pkg` nodes, run from source on simulated time
  (`frontier_scanner` unmodified; the runs shown here use a patched copy of `goal_manager` that blacklists failed goals and gets out of stalls, and in the worlds Nav2 with Regulated Pure Pursuit, see `sim/README.md`).
  Ground truth is used only to score the runs (map accuracy, coverage, drift).
- **Worlds:** mazes and three 26 x 18 m indoor worlds with rooms, angled corridors, pillars, barriers, furniture and ceilings at different heights or missing.

<p align="center"><img src="sim/media/worlds.png" width="900"></p>

Exploration of the three worlds (same renderer: 3D map left, 2D map on the floor plane right; each gif is the exploration in 5 s):

<p align="center"><img src="sim/media/explore_offices.gif" width="800"><br><sub>offices: 97.2 % of the traversable area (strict) in 928 s, 179 m walked (some walls of the rooms seen again late are doubled in the 3D map: SLAM drift, no loop closure)</sub></p>
<p align="center"><img src="sim/media/explore_warehouse.gif" width="800"><br><sub>warehouse: 98.6 % of the traversable area (strict) in 531 s, 76 m walked</sub></p>
<p align="center"><img src="sim/media/explore_apartments.gif" width="800"><br><sub>apartments: 98.1 % in 696 s, 110 m walked (video up to 718 s; the run stopped at 826 s with no frontiers left)</sub></p>

One run per world with the final configuration; the earlier variants and their failures are in `sim/README.md`.

Setup, commands, every result and what was found along the way (SLAM drift on loops, projector comparison, Nav2 margins, issues of the exploration nodes,
real-time performance): **[sim/README.md](sim/README.md)**.

---

## Real robot

The Go2 runs the official Unitree modules ([ROS2 service](https://support.unitree.com/home/en/developer/ROS2_service),
[SLAM and navigation service](https://support.unitree.com/home/en/developer/SLAM%20and%20Navigation_service)): their SLAM works on the Jetson,
their navigation has no obstacle avoidance, so Nav2 is used instead. Pieces in this repository:
- `share/params_mid360.yaml`: SLAM parameters for the Mid-360;
- `ros2_ws/tfl1.py`: static transform of the L1 lidar (`python3 tfl1.py --x 0.2 --alpha 167`);
- `share/nav2_params_robot.yaml`, `share/bringup_launch.py`, `share/navigate_w_replanning_and_recovery.xml`: Nav2 configuration;
- `ros2_ws/src/explorer_pkg`: projector and exploration nodes (`ros2 launch explorer_pkg explorer.launch.py`);
- `ros2_ws/map.rviz`: RViz layout.

A velocity bridge from `/cmd_vel` to the Unitree sport API is needed and is not part of this repository.

![2D map built on the real robot](repo_img/map_2d.png)
