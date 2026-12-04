#!/usr/bin/env bash
# Fetches the third-party controllers tried in simulation, at pinned commits, into sim/third_party/
# (git-ignored) and applies the small MuJoCo 4.x compatibility patch. Run from anywhere.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p third_party policies
fetch() { # name url commit
  if [ ! -d "third_party/$1/.git" ]; then git clone -q "$2" "third_party/$1"; fi
  git -C "third_party/$1" fetch -q --depth 1 origin "$3" 2>/dev/null || true
  git -C "third_party/$1" checkout -q "$3"
}
fetch rl_sar                      https://github.com/fan-ziqi/rl_sar.git                          376d42c9b128f963ab08579762d5a216a976ce39
fetch livox_laser_simulation       https://github.com/Livox-SDK/livox_laser_simulation.git         1cce1073633a062b92e30243a4c2920e45551bb5
fetch FAST_LIO_ROS2                https://github.com/Ericsii/FAST_LIO_ROS2.git                    2fffc570a25d0df172720bac034fbdb6a13d2162
fetch quadruped_wbc               https://github.com/benaziel/quadruped_wbc.git                   9b757ac73147f0d823e67efcf5e7b7c23d6cd5b8
fetch quadruped-locomotion-mujoco https://github.com/vedmunj-iitb/quadruped-locomotion-mujoco.git 0b914e4e138f6d2ec1b5428031d936c10d49cdd1
# quadruped-locomotion-mujoco expects the menagerie model under its own third_party/
(cd third_party/quadruped-locomotion-mujoco && bash get_model.sh >/dev/null)
# FAST-LIO submodules (ikd-Tree)
git -C third_party/FAST_LIO_ROS2 submodule update --init --recursive -q
# RL policies (TorchScript, Apache-2.0, trained in robot_lab / HIMLoco)
cp third_party/rl_sar/policy/go2/robot_lab/policy.pt policies/go2_robot_lab.pt
cp third_party/rl_sar/policy/go2/himloco/himloco.pt   policies/go2_himloco.pt
# MuJoCo >= 4: data.qM -> data.M and mj_fullM(m, d, dst) (quadruped_wbc targets 3.x)
sed -i 's/mujoco.mj_fullM(self.model, M, data.qM)/mujoco.mj_fullM(self.model, data, M)/' third_party/quadruped_wbc/src/robot_state.py
echo "ok"
