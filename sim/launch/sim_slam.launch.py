"""Simulated Go2+Mid-360 (one node) + FAST-LIO + TF bridge + 3D->2D projector.
ros2 launch sim/launch/sim_slam.launch.py [rtf:=1.0] [projector:=ref|rt|none]"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROJ_REF = {  # the repo's own map_projector_bayesian, parameters adapted to the FAST-LIO frame (sensor start = z 0, ground = -0.4)
    "use_sim_time": True, "z_min": -0.25, "z_max": 0.9, "obstacle_thresh": 2, "resolution": 0.1, "width": 40.0, "height": 40.0,
    "lio_sam_cloud_topic": "/cloud_registered", "l1_cloud_topic": "/unused_l1", "lio_sam_cloud_skip": 1, "map_topic": "/projected_map",
    "publish_interval": 1.0, "prob_pos_tresh": 0.7, "prob_neg_tresh": 0.3, "log_odds_max_incr": 0.9, "log_odds_min_incr": 0.2}


def generate_launch_description():
    proj = LaunchConfiguration("projector")
    return LaunchDescription([
        DeclareLaunchArgument("rtf", default_value="1.0"), DeclareLaunchArgument("projector", default_value="ref"),
        DeclareLaunchArgument("start_row", default_value="7.5"), DeclareLaunchArgument("start_col", default_value="6"),
        DeclareLaunchArgument("start_yaw", default_value="0.0"), DeclareLaunchArgument("map_size", default_value="40"), DeclareLaunchArgument("map_res", default_value="0.1"),
        DeclareLaunchArgument("maze", default_value=os.path.join(SIM, "../share/maze_creator/maze.txt")),
        ExecuteProcess(cmd=["python", os.path.join(SIM, "ros/nodes/go2_sim_node.py"), "--ros-args",
                            "-p", ["rtf:=", LaunchConfiguration("rtf")], "-p", ["maze:=", LaunchConfiguration("maze")], "-p", ["start_row:=", LaunchConfiguration("start_row")],
                            "-p", ["start_col:=", LaunchConfiguration("start_col")], "-p", ["start_yaw:=", LaunchConfiguration("start_yaw")]],
                       output="screen"),
        Node(package="fast_lio", executable="fastlio_mapping", name="fastlio_mapping", output="screen",
             parameters=[os.path.join(SIM, "config/fastlio_mid360_sim.yaml"), {"use_sim_time": True}]),
        ExecuteProcess(cmd=["python", os.path.join(SIM, "ros/nodes/slam_tf_bridge.py"), "--ros-args", "-p", "use_sim_time:=true"], output="screen"),
        ExecuteProcess(cmd=["python", os.path.join(SIM, "ros/nodes/map_projector_rt.py"), "--ros-args", "-p", "use_sim_time:=true", "-p", ["width:=", LaunchConfiguration("map_size"), ".0"], "-p", ["height:=", LaunchConfiguration("map_size"), ".0"], "-p", ["resolution:=", LaunchConfiguration("map_res")]], output="screen",
                       condition=IfCondition(PythonExpression(["'", proj, "' == 'rt'"]))),
        Node(package="map_projector_ref", executable="map_projector_bayesian", name="map_projector", output="screen",
             parameters=[PROJ_REF], condition=IfCondition(PythonExpression(["'", proj, "' == 'ref'"]))),
    ])
