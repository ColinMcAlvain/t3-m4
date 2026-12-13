import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    RegisterEventHandler,
    LogInfo,
    EmitEvent
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    EqualsSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression
)

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    description_pkg = get_package_share_directory('t3_m4_description')
    gazebo_pkg = get_package_share_directory('t3_m4_gazebo')
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')
    control_pkg = get_package_share_directory('t3_m4_control')
    bringup_pkg = get_package_share_directory('t3_m4_bringup')
    localization_pkg = get_package_share_directory('t3_m4_localization')
    slam_pkg = get_package_share_directory('t3_m4_slam')

    rviz_config = os.path.join(bringup_pkg, 'config', 'display.rviz')

    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz alongside Gazebo'
    )

    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Launch the T3-M4 articulation controls'
    )

    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='manual',
        choices=['manual', 'mapping'],
        description='Robot operating mode'
    )

    xacro_file = os.path.join(
        description_pkg, 'urdf', 't3_m4.urdf.xacro'
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='empty',
        description='Gazebo world name without the .sdf extension'
    )

    spawn_x_arg = DeclareLaunchArgument('spawn_x', default_value='0.0')
    spawn_y_arg = DeclareLaunchArgument('spawn_y', default_value='0.0')
    spawn_z_arg = DeclareLaunchArgument('spawn_z', default_value=PythonExpression([
        "'1.80' if '", LaunchConfiguration('world'),
        "' in ('hangar', 'hangar_cutaway', 'hangar_enclosed') else '0.30'"
    ]))
    spawn_yaw_arg = DeclareLaunchArgument('spawn_yaw', default_value='0.0')

    world_name = LaunchConfiguration('world')
    world_file = PathJoinSubstitution([
        gazebo_pkg, 'worlds', [world_name, '.sdf']
    ])

    bridge_file = os.path.join(
        gazebo_pkg, 'config', 'bridge.yaml'
    )

    controllers_file = os.path.join(
        control_pkg, 'config', 'controllers.yaml'
    )

    resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(description_pkg)
    )

    models_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.join(gazebo_pkg, 'models')
    )

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' enable_ros2_control:=true',
            ' controllers_file:=', controllers_file
        ]),
        value_type=str
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': ['-r ', world_file],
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
            '-world', world_name,
            '-topic', '/robot_description',
            '-name', 't3_m4',
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', LaunchConfiguration('spawn_z'),
            '-Y', LaunchConfiguration('spawn_yaw')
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

    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            'joint_trajectory_controller',
            'diff_drive_controller',
            '--controller-manager', '/controller_manager',
            '--param-file', controllers_file,
            '--controller-manager-timeout', '60',
            '--switch-timeout', '60',
            '--service-call-timeout', '60',
            '--activate-as-group'
        ]
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                localization_pkg, 'launch', 'localization.launch.py'
            )
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg, 'launch', 'slam.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(
            EqualsSubstitution(LaunchConfiguration('mode'), 'mapping')
        )
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[
            os.path.join(control_pkg, 'config', 'twist_mux.yaml')
        ],
        remappings=[
            ('cmd_vel_out', '/diff_drive_controller/cmd_vel')
        ]
    )

    articulation_gui = Node(
        package='t3_m4_control',
        executable='articulation_gui',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'simulation_mode': True,
            'controllers_file': controllers_file,
            'use_sim_time': True
        }],
        remappings=[
            ('/diff_drive_controller/cmd_vel', '/cmd_vel_manual')
        ],
        condition=IfCondition(LaunchConfiguration('gui'))
    )

    def on_spawn_exit(event, context):
        if event.returncode != 0:
            return [
                LogInfo(msg='T3-M4 spawn failed; controllers will not start.'),
                EmitEvent(event=Shutdown(reason='Robot spawn failed'))
            ]
        return [controller_spawner]

    start_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=on_spawn_exit
        )
    )

    def on_controllers_exit(event, context):
        if event.returncode != 0:
            return [LogInfo(msg='Controller activation failed; Twist Mux, localization, SLAM, RViz and articulation GUI will not start.')]
        return [twist_mux, localization, slam, rviz, articulation_gui]

    start_subsystems = RegisterEventHandler(
        OnProcessExit(
            target_action=controller_spawner,
            on_exit=on_controllers_exit
        )
    )

    return LaunchDescription([
        rviz_arg,
        gui_arg,
        mode_arg,
        world_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_z_arg,
        spawn_yaw_arg,
        resource_path,
        models_path,
        gazebo,
        robot_state_publisher,
        bridge,
        start_controllers,
        start_subsystems,
        spawn_robot
    ])
