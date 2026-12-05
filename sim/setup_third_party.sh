#!/usr/bin/env bash
# Fetches the third-party code of the simulator at pinned commits into sim/third_party/ (git-ignored):
# Go2 controller (+ MuJoCo Menagerie model), Mid-360 scan pattern, FAST-LIO. Run from anywhere.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p third_party
fetch() { # name url commit
  if [ ! -d "third_party/$1/.git" ]; then git clone -q "$2" "third_party/$1"; fi
  git -C "third_party/$1" fetch -q --depth 1 origin "$3" 2>/dev/null || true
  git -C "third_party/$1" checkout -q "$3"
}
fetch livox_laser_simulation       https://github.com/Livox-SDK/livox_laser_simulation.git         1cce1073633a062b92e30243a4c2920e45551bb5
fetch FAST_LIO_ROS2                https://github.com/Ericsii/FAST_LIO_ROS2.git                    2fffc570a25d0df172720bac034fbdb6a13d2162
fetch quadruped-locomotion-mujoco https://github.com/vedmunj-iitb/quadruped-locomotion-mujoco.git 0b914e4e138f6d2ec1b5428031d936c10d49cdd1
# quadruped-locomotion-mujoco expects the menagerie model under its own third_party/
(cd third_party/quadruped-locomotion-mujoco && bash get_model.sh >/dev/null)
# FAST-LIO submodules (ikd-Tree)
git -C third_party/FAST_LIO_ROS2 submodule update --init --recursive -q
echo "ok"
