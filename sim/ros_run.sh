#!/usr/bin/env bash
# Run a command inside the Humble env with the sim workspace sourced.  usage: sim/ros_run.sh ros2 topic list
export MAMBA_ROOT_PREFIX=/opt/mm/root
cd "$(dirname "$0")"
exec /opt/mm/micromamba run -n humble bash -c 'source ros_ws/install/setup.bash && exec "$@"' _ "$@"
