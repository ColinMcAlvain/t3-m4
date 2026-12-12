from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    config_dir = PathJoinSubstitution([FindPackageShare('t3_m4_navigation'), 'config'])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='nav2_planner',
            executable='planner_server',
            output='screen',
            parameters=[
                PathJoinSubstitution([config_dir, 'planner.yaml']),
                PathJoinSubstitution([config_dir, 'costmaps.yaml']),
                {'use_sim_time': use_sim_time}
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_planning',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': ['planner_server']
            }],
        ),
    ])
