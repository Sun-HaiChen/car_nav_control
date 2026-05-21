import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory("car_akm_nav2")
    control_dir = get_package_share_directory("car_control_system")
    base_pkg_dir = get_package_share_directory("origincar_base")

    nav_backend = LaunchConfiguration("nav_backend")
    use_sim_time = LaunchConfiguration("use_sim_time")
    map_file = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")
    cartographer_config = LaunchConfiguration("cartographer_config")
    use_car_control = LaunchConfiguration("use_car_control")
    waypoint_file = LaunchConfiguration("waypoint_file")
    odom_topic = LaunchConfiguration("odom_topic")
    drive_topic = LaunchConfiguration("drive_topic")
    start_base = LaunchConfiguration("start_base")

    default_map = os.path.join(pkg_dir, "maps", "room.yaml")
    default_cartographer_config = os.path.join(pkg_dir, "config", "cartographer.lua")
    default_waypoint_file = os.path.join(control_dir, "config", "sample_centerline.csv")
    base_launch = os.path.join(base_pkg_dir, "launch", "base_serial.launch.py")

    amcl_params = os.path.join(pkg_dir, "config", "amcl_nav2_params.yaml")
    lidar_params = os.path.join(pkg_dir, "config", "lidar_nav2_params.yaml")
    cartographer_params = os.path.join(pkg_dir, "config", "cartographer_nav2_params.yaml")
    amcl_planner = os.path.join(pkg_dir, "config", "car_navigation2_racing_planner.yaml")
    amcl_controller = os.path.join(pkg_dir, "config", "car_navigation2_ackermann_controller.yaml")
    lidar_planner = os.path.join(pkg_dir, "config", "car_lidar_nav2_racing_planner.yaml")
    lidar_controller = os.path.join(pkg_dir, "config", "car_lidar_nav2_ackermann_controller.yaml")
    carto_planner = os.path.join(pkg_dir, "config", "car_cartographer_racing_planner.yaml")
    carto_controller = os.path.join(pkg_dir, "config", "car_cartographer_ackermann_controller.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("nav_backend", default_value="amcl"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("map", default_value=default_map),
        DeclareLaunchArgument("params_file", default_value=amcl_params),
        DeclareLaunchArgument("cartographer_config", default_value=default_cartographer_config),
        DeclareLaunchArgument("use_car_control", default_value="true"),
        DeclareLaunchArgument("waypoint_file", default_value=default_waypoint_file),
        DeclareLaunchArgument("odom_topic", default_value="/odom"),
        DeclareLaunchArgument("drive_topic", default_value="/ackermann_cmd"),
        DeclareLaunchArgument("start_base", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch),
            condition=IfCondition(start_base),
            launch_arguments={"akmcar": "true"}.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_dir, "launch", "amcl_backend.launch.py")),
            condition=IfCondition(PythonExpression(["'", nav_backend, "' == 'amcl'"])),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "map": map_file,
                "params_file": params_file,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_dir, "launch", "lidar_backend.launch.py")),
            condition=IfCondition(PythonExpression(["'", nav_backend, "' == 'lidar'"])),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "map": map_file,
                "params_file": params_file,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_dir, "launch", "cartographer_backend.launch.py")),
            condition=IfCondition(PythonExpression(["'", nav_backend, "' == 'cartographer'"])),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "map": map_file,
                "params_file": params_file,
                "cartographer_config": cartographer_config,
            }.items(),
        ),

        Node(
            package="car_control_system",
            executable="ackermann_cmd_vel_bridge_node",
            name="ackermann_cmd_vel_bridge",
            output="screen",
            condition=IfCondition(PythonExpression(["'", use_car_control, "' == 'true' and '", nav_backend, "' == 'amcl'"])),
            parameters=[{
                "wheelbase": 0.14,
                "steering_limit_rad": 0.85,
                "max_speed": 0.65,
                "min_turning_speed": 0.08,
                "cmd_vel_topic": "/cmd_vel",
                "drive_topic": drive_topic,
                "enable_lidar_safety": True,
                "scan_topic": "/scan",
                "obstacle_front_angle_deg": 42.0,
                "obstacle_stop_distance": 0.30,
                "obstacle_slow_distance": 0.75,
                "scan_timeout_sec": 0.30,
                "safety_corridor_width": 0.34,
                "dynamic_stop_time": 0.35,
                "dynamic_stop_margin": 0.08,
            }],
        ),
        Node(
            package="car_control_system",
            executable="ackermann_cmd_vel_bridge_node",
            name="ackermann_cmd_vel_bridge",
            output="screen",
            condition=IfCondition(PythonExpression(["'", use_car_control, "' == 'true' and '", nav_backend, "' == 'lidar'"])),
            parameters=[{
                "wheelbase": 0.14,
                "steering_limit_rad": 0.85,
                "max_speed": 0.65,
                "min_turning_speed": 0.08,
                "cmd_vel_topic": "/cmd_vel",
                "drive_topic": drive_topic,
                "enable_lidar_safety": True,
                "scan_topic": "/scan_filtered",
                "obstacle_front_angle_deg": 42.0,
                "obstacle_stop_distance": 0.30,
                "obstacle_slow_distance": 0.75,
                "scan_timeout_sec": 0.30,
                "safety_corridor_width": 0.34,
                "dynamic_stop_time": 0.35,
                "dynamic_stop_margin": 0.08,
            }],
        ),
        Node(
            package="car_control_system",
            executable="ackermann_cmd_vel_bridge_node",
            name="ackermann_cmd_vel_bridge",
            output="screen",
            condition=IfCondition(PythonExpression(["'", use_car_control, "' == 'true' and '", nav_backend, "' == 'cartographer'"])),
            parameters=[{
                "wheelbase": 0.14,
                "steering_limit_rad": 0.85,
                "max_speed": 0.65,
                "min_turning_speed": 0.08,
                "cmd_vel_topic": "/cmd_vel",
                "drive_topic": drive_topic,
                "enable_lidar_safety": True,
                "scan_topic": "/scan",
                "obstacle_front_angle_deg": 42.0,
                "obstacle_stop_distance": 0.30,
                "obstacle_slow_distance": 0.75,
                "scan_timeout_sec": 0.30,
                "safety_corridor_width": 0.34,
                "dynamic_stop_time": 0.35,
                "dynamic_stop_margin": 0.08,
            }],
        ),
    ])
