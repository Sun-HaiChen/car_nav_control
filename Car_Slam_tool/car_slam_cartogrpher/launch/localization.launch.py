import os
import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('car_slam_cartogrpher')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    use_sim_time = launch.substitutions.LaunchConfiguration('use_sim_time', default='false')
    cartographer_config_path = launch.substitutions.LaunchConfiguration(
        'cartographer_config', default=os.path.join(pkg_dir, 'config', 'cartographer_localization.lua'))
    map_filename = launch.substitutions.LaunchConfiguration(
        'map_filename', default='')
    resolution = launch.substitutions.LaunchConfiguration('resolution', default='0.05')
    publish_period_sec = launch.substitutions.LaunchConfiguration('publish_period_sec', default='1.0')

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument('use_sim_time', 
                                             default_value=use_sim_time,
                                             description='Use simulation clock if true'),
        launch.actions.DeclareLaunchArgument('cartographer_config', 
                                             default_value=cartographer_config_path,
                                             description='Full path to cartographer config'),
        launch.actions.DeclareLaunchArgument('map_filename', 
                                             default_value=map_filename,
                                             description='Full path to the .pbstream map file'),
        launch.actions.DeclareLaunchArgument('resolution', 
                                             default_value=resolution,
                                             description='Resolution of the occupancy grid'),
        launch.actions.DeclareLaunchArgument('publish_period_sec', 
                                             default_value=publish_period_sec,
                                             description='Publish period of the occupancy grid'),

        launch_ros.actions.Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-configuration_directory', os.path.join(pkg_dir, 'config'),
                '-configuration_basename', 'cartographer_localization.lua',
                '-load_state_filename', map_filename,
            ],
            remappings=[
                ('scan', '/scan'),
            ]
        ),

        launch_ros.actions.Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-resolution', resolution,
                '-publish_period_sec', publish_period_sec,
            ]
        ),

        launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        ),
    ])