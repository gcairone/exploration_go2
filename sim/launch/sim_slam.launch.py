"""Simulated Go2+Mid-360 (one node) + FAST-LIO.  ros2 launch sim/launch/sim_slam.launch.py [rtf:=1.0] [rviz:=false]"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rtf", default_value="1.0"),
        DeclareLaunchArgument("start_row", default_value="7"), DeclareLaunchArgument("start_col", default_value="6"),
        DeclareLaunchArgument("start_yaw", default_value="0.0"),
        ExecuteProcess(cmd=["python", os.path.join(SIM, "ros/nodes/go2_sim_node.py"), "--ros-args",
                            "-p", ["rtf:=", LaunchConfiguration("rtf")], "-p", ["start_row:=", LaunchConfiguration("start_row")],
                            "-p", ["start_col:=", LaunchConfiguration("start_col")], "-p", ["start_yaw:=", LaunchConfiguration("start_yaw")]],
                       output="screen"),
        Node(package="fast_lio", executable="fastlio_mapping", name="fastlio_mapping", output="screen",
             parameters=[os.path.join(SIM, "config/fastlio_mid360_sim.yaml"), {"use_sim_time": True}]),
    ])
