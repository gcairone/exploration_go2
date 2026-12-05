#!/bin/bash
# Closed-loop exploration test with the explorer_pkg nodes (frontier_scanner + goal_manager) on the simulated Go2:
#   explore_run.sh MAZE.txt|WORLD.json START_ROW START_COL MAP_SIZE_M TIMEOUT_S OUT_PREFIX   (a world .json has its start: pass 0 0)
# env: EXPLORER_PKG (default: the unmodified nodes in ros2_ws), NAV2_PARAMS, EXPLORER_PARAMS, MAP_RES, RTF, RECORD=1 + REC_ARGS
# sim + FAST-LIO + ray-traced projector + Nav2 + explorer nodes (run from the source tree, params: config/explorer_sim.yaml) + passive evaluator.
cd "$(dirname "$0")"; MAZE=$1; SR=$2; SC=$3; SZ=$4; TMO=$5; OUT=$6; mkdir -p "$(dirname "$OUT")"
PKG=${EXPLORER_PKG:-$PWD/../ros2_ws/src/explorer_pkg}   # EXPLORER_PKG=$PWD/explorer_patched uses the patched goal_manager
(setsid ./ros_run.sh ros2 launch launch/sim_slam.launch.py rtf:=${RTF:-1.0} projector:=rt maze:=$MAZE start_row:=$SR start_col:=$SC map_size:=$SZ map_res:=${MAP_RES:-0.1} > "$OUT.sim.log" 2>&1 &); sleep 6
(setsid ./ros_run.sh ros2 launch launch/nav2_sim.launch.py > "$OUT.nav2.log" 2>&1 &); sleep 45
(setsid ./ros_run.sh env PYTHONPATH=$PKG python -c "from explorer_pkg.frontier_scanner import main; main()" --ros-args --params-file ${EXPLORER_PARAMS:-config/explorer_sim.yaml} -p use_sim_time:=true > "$OUT.scanner.log" 2>&1 &)
(setsid ./ros_run.sh env PYTHONPATH=$PKG python -c "from explorer_pkg.goal_manager import main; main()" --ros-args --params-file ${EXPLORER_PARAMS:-config/explorer_sim.yaml} -p use_sim_time:=true > "$OUT.gm.log" 2>&1 &)
[ -n "$RECORD" ] && (setsid ./ros_run.sh python3 ros/nodes/record_run.py "$OUT.rec.npz" ${REC_ARGS} > "$OUT.rec.log" 2>&1 &)
./ros_run.sh python3 ros/nodes/explore_eval.py "$OUT" "$MAZE" $SR $SC $TMO > "$OUT.eval.log" 2>&1
pkill -f record_run; sleep 4; pkill -f "ros2 launch"; pkill -f go2_sim_node; pkill -f fastlio_mapping; pkill -f map_projector_rt; pkill -f slam_tf_bridge; pkill -f "frontier_scanner|goal_manager"
pkill -f "controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|waypoint_follower|lifecycle_manager|smoother_server"
echo done > "$OUT.DONE"
