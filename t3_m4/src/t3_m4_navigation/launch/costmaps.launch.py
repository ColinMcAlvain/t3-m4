from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = PathJoinSubstitution([
        FindPackageShare('t3_m4_navigation'), 'config', 'costmaps.yaml'
    ])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        *[
            Node(
                package='nav2_costmap_2d',
                executable='nav2_costmap_2d',
                name=name,
                namespace=name,
                output='screen',
                parameters=[params_file, {
                    'use_sim_time': ParameterValue(use_sim_time, value_type=bool)
                }],
            )
            for name in ('global_costmap', 'local_costmap')
        ],
    ])
