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
            package='nav2_controller',
            executable='controller_server',
            output='screen',
            remappings=[('cmd_vel', '/diff_drive_controller/cmd_vel')],
            parameters=[
                PathJoinSubstitution([config_dir, 'controller.yaml']),
                PathJoinSubstitution([config_dir, 'costmaps.yaml']),
                {'use_sim_time': use_sim_time}
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_control',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': ['controller_server']
            }],
        ),
    ])
