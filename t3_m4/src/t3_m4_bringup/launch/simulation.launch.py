import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    description_pkg = get_package_share_directory('t3_m4_description')
    gazebo_pkg = get_package_share_directory('t3_m4_gazebo')
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(
        description_pkg, 'urdf', 't3_m4.urdf.xacro'
    )

    world_file = os.path.join(
        gazebo_pkg, 'worlds', 'empty.sdf'
    )

    bridge_file = os.path.join(
        gazebo_pkg, 'config', 'bridge.yaml'
    )

    resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(description_pkg)
    )

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': world_file,
            'on_exit_shutdown': 'true'
        }.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-world', 'empty',
            '-topic', '/robot_description',
            '-name', 't3_m4',
            '-z', '0.30'
        ]
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_file
        }]
    )

    return LaunchDescription([
        resource_path,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge
    ])