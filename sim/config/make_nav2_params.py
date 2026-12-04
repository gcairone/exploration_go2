#!/usr/bin/env python3
"""Derive config/nav2_sim.yaml from Humble's default nav2_params.yaml (so node/plugin names are right) with the
changes needed for the simulated Go2.  Run inside the Humble env:  sim/ros_run.sh python sim/config/make_nav2_params.py"""
import copy, os, yaml
B = os.path.join(os.environ["CONDA_PREFIX"], "share/nav2_bringup/params/nav2_params.yaml")
p = yaml.safe_load(open(B))
out = {k: copy.deepcopy(p[k]) for k in ("bt_navigator", "controller_server", "local_costmap", "global_costmap", "planner_server",
                                        "smoother_server", "behavior_server", "waypoint_follower", "velocity_smoother")}
VX, WZ = 0.25, 0.8      # go2_sim wrapper: |wz| <= 0.8 only while vx <= 0.25 (see go2_sim.py envelope)
bt = out["bt_navigator"]["ros__parameters"]; bt["odom_topic"] = "/odom"
c = out["controller_server"]["ros__parameters"]
c["general_goal_checker"].update(xy_goal_tolerance=0.15, yaw_goal_tolerance=0.5)
f = c["FollowPath"]
f.update(max_vel_x=VX, min_vel_x=0.0, max_vel_y=0.0, max_vel_theta=WZ, max_speed_xy=VX, min_speed_xy=0.0, min_speed_theta=0.0,
         acc_lim_x=1.0, acc_lim_theta=2.0, decel_lim_x=-1.0, decel_lim_theta=-2.0, xy_goal_tolerance=0.15, sim_time=2.0)
f["BaseObstacle.scale"] = 0.1
# 2D map from the 3D SLAM cloud is the ONLY obstacle source for both costmaps (no /scan on this robot)
RAD, INFL = 0.25, 0.40
lc = out["local_costmap"]["local_costmap"]["ros__parameters"]
lc.update(global_frame="map", rolling_window=True, width=4, height=4, resolution=0.05, robot_radius=RAD, plugins=["static_layer", "inflation_layer"])
lc["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer", "map_topic": "/projected_map", "map_subscribe_transient_local": True,
                      "subscribe_to_updates": False}
lc["inflation_layer"].update(cost_scaling_factor=4.0, inflation_radius=INFL)
lc.pop("voxel_layer", None)
gc = out["global_costmap"]["global_costmap"]["ros__parameters"]
gc.update(robot_radius=RAD, resolution=0.1, track_unknown_space=True, plugins=["static_layer", "inflation_layer"])
gc["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer", "map_topic": "/projected_map", "map_subscribe_transient_local": True,
                      "subscribe_to_updates": False}
gc["inflation_layer"].update(cost_scaling_factor=4.0, inflation_radius=INFL)
gc.pop("obstacle_layer", None)
pl = out["planner_server"]["ros__parameters"]["GridBased"]; pl.update(use_astar=True, allow_unknown=False, tolerance=0.3)
vs = out["velocity_smoother"]["ros__parameters"]
vs.update(max_velocity=[VX, 0.0, WZ], min_velocity=[-0.2, 0.0, -WZ], max_accel=[1.0, 0.0, 2.0], max_decel=[-1.0, 0.0, -2.0])
bh = out["behavior_server"]["ros__parameters"]; bh.update(max_rotational_vel=0.6, min_rotational_vel=0.3)
yaml.safe_dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "nav2_sim.yaml"), "w"), sort_keys=False)
print("wrote nav2_sim.yaml")
