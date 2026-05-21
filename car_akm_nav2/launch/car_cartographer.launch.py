import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg_dir = get_package_share_directory("car_akm_nav2")
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_dir, "launch", "bringup.launch.py")),
            launch_arguments={
                "nav_backend": "cartographer",
                "params_file": os.path.join(pkg_dir, "config", "cartographer_nav2_params.yaml"),
                "map": os.path.join(pkg_dir, "maps", "room.yaml"),
                "cartographer_config": os.path.join(pkg_dir, "config", "cartographer.lua"),
            }.items(),
        ),
    ])
