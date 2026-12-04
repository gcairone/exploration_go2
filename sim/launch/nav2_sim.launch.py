"""Nav2 (Humble navigation stack, no map_server/amcl: map comes from /projected_map, localisation from FAST-LIO via the TF bridge)."""
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PARAMS = os.environ.get("NAV2_PARAMS", os.path.join(SIM, "config/nav2_sim.yaml"))   # e.g. config/nav2_sim_res05.yaml


def generate_launch_description():
    nav = os.path.join(get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py")
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(nav), launch_arguments={
        "use_sim_time": "true", "autostart": "true", "params_file": PARAMS}.items())])
