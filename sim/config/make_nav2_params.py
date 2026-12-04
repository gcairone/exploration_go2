#!/usr/bin/env python3
"""Derive config/nav2_sim.yaml from Humble's default nav2_params.yaml (so node/plugin names are right) with the
changes needed for the simulated Go2.  Run inside the Humble env:  sim/ros_run.sh python sim/config/make_nav2_params.py"""
import copy, os, sys, yaml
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
# default = the values of share/nav2_params_robot.yaml (robot_radius 0.22, inflation 0.35, cost scaling 3.0);
# "footprint" = Go2 body as a 0.70 x 0.32 m rectangle (inscribed radius 0.16 instead of 0.22) -> wider band in 1 m corridors
MODE = sys.argv[1] if len(sys.argv) > 1 else "radius"
GRES = float(sys.argv[2]) if len(sys.argv) > 2 else 0.1       # global costmap resolution (match the projector map)
OUTNAME = sys.argv[3] if len(sys.argv) > 3 else "nav2_sim.yaml"
LRAD = float(sys.argv[4]) if len(sys.argv) > 4 else None     # local-costmap robot radius (DWB collision check); default = global radius
RAD, INFL, CS = 0.22, 0.35, 3.0
FOOT = "[[0.35, 0.16], [0.35, -0.16], [-0.35, -0.16], [-0.35, 0.16]]"
if MODE == "footprint": INFL = 0.45
# "hybrid" (rooms and doors): global plan keeps the centre >= 0.30 m from obstacles (a turning Go2 sweeps ~0.38 m), DWB checks the real body
if MODE.startswith("hybrid") or MODE == "omni": RAD, INFL = 0.30, 0.55
# "omni" = hybrid + lateral/backward motion (no shim: the shim doubled the controller's missed-rate warnings on 4 cores)
# "hybrid_shim": + Nav2 RotationShimController around DWB (turns in place towards the path first; DWB alone oscillates left/right at sharp turns into doors)
lc = out["local_costmap"]["local_costmap"]["ros__parameters"]
lc.update(global_frame="map", rolling_window=True, width=4, height=4, resolution=0.05, robot_radius=RAD, plugins=["static_layer", "inflation_layer"])
lc["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer", "map_topic": "/projected_map", "map_subscribe_transient_local": True,
                      "subscribe_to_updates": False}
lc["inflation_layer"].update(cost_scaling_factor=CS, inflation_radius=INFL)
lc.pop("voxel_layer", None)
gc = out["global_costmap"]["global_costmap"]["ros__parameters"]
gc.update(robot_radius=RAD, resolution=GRES, track_unknown_space=True, plugins=["static_layer", "inflation_layer"])
gc["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer", "map_topic": "/projected_map", "map_subscribe_transient_local": True,
                      "subscribe_to_updates": False}
gc["inflation_layer"].update(cost_scaling_factor=CS, inflation_radius=INFL)
gc.pop("obstacle_layer", None)
if LRAD is not None: lc["robot_radius"] = LRAD
if MODE == "footprint":
    for cm in (lc, gc): cm.pop("robot_radius", None); cm["footprint"] = FOOT
if MODE.startswith("hybrid") or MODE == "omni": lc.pop("robot_radius", None); lc["footprint"] = FOOT
if MODE in ("hybrid_omni", "omni"):   # + the Go2 can side-step and walk backwards: lets DWB get out of a corner it cannot turn in (0.7 m body)
    f.update(min_vel_x=-0.15, min_vel_y=-0.2, max_vel_y=0.2, vy_samples=5, vx_samples=10) if MODE == "omni" else f.update(min_vel_x=-0.15, min_vel_y=-0.2, max_vel_y=0.2, vy_samples=7, vx_samples=12)
if MODE in ("hybrid_shim", "hybrid_omni"):
    f.update(plugin="nav2_rotation_shim_controller::RotationShimController", primary_controller="dwb_core::DWBLocalPlanner",
             angular_dist_threshold=0.6, forward_sampling_distance=0.5, rotate_to_heading_angular_vel=0.6, max_angular_accel=2.0, simulate_ahead_time=1.0)
pl = out["planner_server"]["ros__parameters"]["GridBased"]; pl.update(use_astar=True, allow_unknown=False, tolerance=0.3)
vs = out["velocity_smoother"]["ros__parameters"]
VY = 0.2 if MODE in ("hybrid_omni", "omni") else 0.0
vs.update(max_velocity=[VX, VY, WZ], min_velocity=[-0.2, -VY, -WZ], max_accel=[1.0, 1.0, 2.0], max_decel=[-1.0, -1.0, -2.0])
bh = out["behavior_server"]["ros__parameters"]; bh.update(max_rotational_vel=0.6, min_rotational_vel=0.3)
yaml.safe_dump(out, open(os.path.join(os.path.dirname(os.path.abspath(__file__)), OUTNAME), "w"), sort_keys=False)
print("wrote", OUTNAME)
