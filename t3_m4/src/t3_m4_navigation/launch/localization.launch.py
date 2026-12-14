import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    navigation_pkg = get_package_share_directory('t3_m4_navigation')
    slam_pkg = get_package_share_directory('t3_m4_slam')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    map_file = LaunchConfiguration('map')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true'
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(
            navigation_pkg, 'config', 'nav2_params.yaml'
        )
    )

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(
            slam_pkg, 'maps', 'ebon_hawk.yaml'
        )
    )

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': ParameterValue(
                    use_sim_time, value_type=bool
                ),
                'yaml_filename': ParameterValue(
                    map_file, value_type=str
                )
            }
        ]
    )

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': ParameterValue(
                    use_sim_time, value_type=bool
                )
            }
        ]
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': ParameterValue(
                    use_sim_time, value_type=bool
                )
            }
        ]
    )

    return LaunchDescription([
        use_sim_time_arg,
        params_file_arg,
        map_arg,
        map_server,
        amcl,
        lifecycle_manager
    ])