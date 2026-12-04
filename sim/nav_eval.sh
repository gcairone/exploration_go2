#!/bin/bash
# Nav2 evaluation on the simulated Go2:  nav_eval.sh radius|footprint OUT_DIR [N]
#  1. costmap params for the chosen footprint model  2. sim + FAST-LIO + ray-traced projector + Nav2
#  3. a scripted mapping lap  4. N valid random goals (known-free, >=0.3 m from walls) + invalid goals  5. json report
cd "$(dirname "$0")"; MODE=${1:-radius}; OUT=${2:-/tmp/nav_eval}; N=${3:-12}; mkdir -p "$OUT"
./ros_run.sh python config/make_nav2_params.py "$MODE" > /dev/null
(setsid ./ros_run.sh ros2 launch launch/sim_slam.launch.py rtf:=1.0 projector:=rt > "$OUT/sim.log" 2>&1 &); sleep 6
(setsid ./ros_run.sh ros2 launch launch/nav2_sim.launch.py > "$OUT/nav2.log" 2>&1 &); sleep 45
./ros_run.sh python3 ros/nodes/teleop_eval.py "$OUT/lap.npz" maze_loop > "$OUT/lap.log" 2>&1
MODE=battery N=$N NOSTRESS=1 ./ros_run.sh python3 ros/nodes/nav_goals_test.py "$OUT/nav_$MODE.json" > "$OUT/nav_$MODE.log" 2>&1
./ros_run.sh python3 ros/nodes/dump_costmaps.py "$OUT/costmaps_$MODE.png" > /dev/null 2>&1
pkill -f "ros2 launch"; pkill -f go2_sim_node; pkill -f fastlio_mapping; pkill -f map_projector_rt; pkill -f slam_tf_bridge
pkill -f "controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|waypoint_follower|lifecycle_manager|smoother_server"
echo done > "$OUT/DONE"
