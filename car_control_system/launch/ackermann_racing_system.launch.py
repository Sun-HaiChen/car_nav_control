import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("car_control_system")
    base_pkg_dir = get_package_share_directory("origincar_base")
    planner_params = os.path.join(pkg_dir, "config", "racing_planner.yaml")
    controller_params = os.path.join(pkg_dir, "config", "ackermann_controller.yaml")
    default_centerline = os.path.join(pkg_dir, "config", "sample_centerline.csv")
    base_launch = os.path.join(base_pkg_dir, "launch", "base_serial.launch.py")

    waypoint_file = LaunchConfiguration("waypoint_file")
    odom_topic = LaunchConfiguration("odom_topic")
    drive_topic = LaunchConfiguration("drive_topic")
    start_base = LaunchConfiguration("start_base")
    planner_params_file = LaunchConfiguration("planner_params_file")
    controller_params_file = LaunchConfiguration("controller_params_file")

    return LaunchDescription([
        DeclareLaunchArgument(
            "waypoint_file",
            default_value=default_centerline,
            description="CSV centerline file with x,y columns",
        ),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="/odom",
            description="Odometry topic for controller",
        ),
        DeclareLaunchArgument(
            "drive_topic",
            default_value="/ackermann_cmd",
            description="Ackermann command topic",
        ),
        DeclareLaunchArgument(
            "start_base",
            default_value="true",
            description="Whether to start origincar_base serial bringup with Ackermann mode",
        ),
        DeclareLaunchArgument(
            "planner_params_file",
            default_value=planner_params,
            description="Planner parameter file for the racing planner node",
        ),
        DeclareLaunchArgument(
            "controller_params_file",
            default_value=controller_params,
            description="Controller parameter file for the Ackermann controller node",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch),
            condition=IfCondition(start_base),
            launch_arguments={"akmcar": "true"}.items(),
        ),
        Node(
            package="car_control_system",
            executable="global_racing_planner_node",
            name="global_racing_planner",
            output="screen",
            parameters=[
                planner_params_file,
                {"waypoint_file": waypoint_file},
            ],
        ),
        Node(
            package="car_control_system",
            executable="ackermann_controller_node",
            name="ackermann_controller",
            output="screen",
            parameters=[
                controller_params_file,
                {
                    "odom_topic": odom_topic,
                    "drive_topic": drive_topic,
                },
            ],
        ),
    ])
