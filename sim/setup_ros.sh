#!/usr/bin/env bash
# ROS2 Humble (RoboStack/conda) + Nav2 + PCL + FAST-LIO2 built from source, for the simulated pipeline.
# Foxy is not available on Ubuntu 24.04 / RoboStack; Humble is the closest. ~5 GB in /opt/mm. Run setup_third_party.sh first.
set -euo pipefail
cd "$(dirname "$0")"
export MAMBA_ROOT_PREFIX=/opt/mm/root
if [ ! -x /opt/mm/micromamba ]; then
  mkdir -p /opt/mm
  curl -sSL -o /opt/mm/micromamba https://github.com/mamba-org/micromamba-releases/releases/latest/download/micromamba-linux-64
  chmod +x /opt/mm/micromamba
fi
if [ ! -d /opt/mm/root/envs/humble ]; then
  # no explicit python/pcl/eigen pins: they conflict with RoboStack's own pins
  /opt/mm/micromamba create -y -n humble -c robostack-humble -c conda-forge --override-channels \
    ros-humble-ros-base ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-pcl-ros \
    ros-humble-pcl-conversions ros-humble-tf2-ros ros-humble-tf2-eigen ros-humble-rviz2 \
    colcon-common-extensions compilers cmake ninja pkg-config
fi
mkdir -p ros_ws/src
ln -sfn ../../ros/livox_ros_driver2 ros_ws/src/livox_ros_driver2     # msg-only stand-in (FAST-LIO needs the type)
ln -sfn ../../third_party/FAST_LIO_ROS2 ros_ws/src/FAST_LIO_ROS2
(cd ros_ws && /opt/mm/micromamba run -n humble colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release)
echo "use:  sim/ros_run.sh <command>   (e.g. sim/ros_run.sh ros2 topic list)"
