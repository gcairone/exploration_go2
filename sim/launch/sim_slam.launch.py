"""Simulated Go2+Mid-360 (one node) + FAST-LIO + TF bridge + 3D->2D projector.
ros2 launch sim/launch/sim_slam.launch.py [rtf:=1.0] [projector:=rt|none] [maze:=mazes/X.txt|worlds/X.json] [map_size:=40]"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def generate_launch_description():
    proj = LaunchConfiguration("projector")
    return LaunchDescription([
        DeclareLaunchArgument("rtf", default_value="1.0"), DeclareLaunchArgument("projector", default_value="rt"),
        DeclareLaunchArgument("start_row", default_value="7.5"), DeclareLaunchArgument("start_col", default_value="6"),
        DeclareLaunchArgument("start_yaw", default_value="0.0"), DeclareLaunchArgument("map_size", default_value="40"), DeclareLaunchArgument("map_res", default_value="0.1"),
        DeclareLaunchArgument("maze", default_value=os.path.join(SIM, "mazes/maze.txt")),
        ExecuteProcess(cmd=["python", os.path.join(SIM, "ros/nodes/go2_sim_node.py"), "--ros-args",
                            "-p", ["rtf:=", LaunchConfiguration("rtf")], "-p", ["maze:=", LaunchConfiguration("maze")], "-p", ["start_row:=", LaunchConfiguration("start_row")],
                            "-p", ["start_col:=", LaunchConfiguration("start_col")], "-p", ["start_yaw:=", LaunchConfiguration("start_yaw")]],
                       output="screen"),
        Node(package="fast_lio", executable="fastlio_mapping", name="fastlio_mapping", output="screen",
             parameters=[os.path.join(SIM, "config/fastlio_mid360_sim.yaml"), {"use_sim_time": True}]),
        ExecuteProcess(cmd=["python", os.path.join(SIM, "ros/nodes/slam_tf_bridge.py"), "--ros-args", "-p", "use_sim_time:=true"], output="screen"),
        ExecuteProcess(cmd=["python", os.path.join(SIM, "ros/nodes/map_projector_rt.py"), "--ros-args", "-p", "use_sim_time:=true", "-p", ["width:=", LaunchConfiguration("map_size"), ".0"], "-p", ["height:=", LaunchConfiguration("map_size"), ".0"], "-p", ["resolution:=", LaunchConfiguration("map_res")]], output="screen",
                       condition=IfCondition(PythonExpression(["'", proj, "' == 'rt'"]))),
    ])
