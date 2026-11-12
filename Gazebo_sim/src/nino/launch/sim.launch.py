"""Spawn Nino in Gazebo Sim and hold the standing (zero) pose."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    UnsetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Soles are 0.315 m below the torso origin in the zero pose; spawn 2 mm above.
SPAWN_Z = '0.317'


def generate_launch_description():
    nino_share = get_package_share_directory('nino')
    gazebo_share = get_package_share_directory('ros_gz_sim')
    model_path = os.path.join(nino_share, 'urdf', 'nino.urdf.xacro')
    default_world = os.path.join(nino_share, 'worlds', 'empty.sdf')

    world = LaunchConfiguration('world')
    gz_args = LaunchConfiguration('gz_args')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': [gz_args, ' ', world]}.items(),
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/model/nino/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
        ],
        output='screen',
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {
                'robot_description': ParameterValue(
                    Command(['xacro ', model_path, ' sim:=true']), value_type=str
                ),
                'use_sim_time': True,
            }
        ],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'nino',
            '-z', LaunchConfiguration('z'),
            '-R', LaunchConfiguration('roll'),
            '-P', LaunchConfiguration('pitch'),
            '-Y', LaunchConfiguration('yaw'),
        ],
        output='screen',
    )

    # Gazebo starts paused so the robot cannot fall while gz_ros2_control loads
    # its hardware (~2 s). Once the controller manager is up, the hardware holds
    # every joint at its initial_value (hold_joints) and the world is unpaused.
    unpause = ExecuteProcess(
        cmd=['bash', '-c',
             'until ros2 service list 2>/dev/null | grep -q /controller_manager/list_controllers;'
             ' do sleep 0.5; done;'
             ' gz service -s /world/nino_world/control --reqtype gz.msgs.WorldControl'
             ' --reptype gz.msgs.Boolean --timeout 5000 --req "pause: false"'],
        output='screen',
    )

    spawn_controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'forward_position_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '120',
        ],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', PathJoinSubstitution([nino_share, 'rviz', 'nino.rviz'])],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'gz_args',
                default_value='-v 3',
                description='Gazebo Sim flags (add -s for headless). Do not add -r:'
                            ' the launch unpauses once the controllers can hold the robot.',
            ),
            DeclareLaunchArgument(
                'world', default_value=default_world, description='World SDF file.'
            ),
            DeclareLaunchArgument(
                'z', default_value=SPAWN_Z, description='Spawn height of the torso.'
            ),
            DeclareLaunchArgument(
                'rviz', default_value='false', description='Also open RViz.'
            ),
            DeclareLaunchArgument(
                'roll', default_value='0.0', description='Spawn roll [rad].'
            ),
            DeclareLaunchArgument(
                'pitch', default_value='0.0',
                description='Spawn pitch [rad]: 1.5708 = lying face down, -1.5708 = on its back '
                '(use with z:=0.12).',
            ),
            DeclareLaunchArgument(
                'yaw', default_value='0.0', description='Spawn yaw [rad].'
            ),
            SetEnvironmentVariable(
                name='GZ_SIM_RESOURCE_PATH',
                value=[
                    os.path.dirname(nino_share),
                    os.pathsep,
                    EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
                ],
            ),
            # Avoid loading incompatible GTK libraries inherited from Snap VS Code.
            UnsetEnvironmentVariable(name='GTK_PATH'),
            UnsetEnvironmentVariable(name='GTK_EXE_PREFIX'),
            UnsetEnvironmentVariable(name='GTK_MODULES'),
            UnsetEnvironmentVariable(name='GTK3_MODULES'),
            UnsetEnvironmentVariable(name='GDK_PIXBUF_MODULEDIR'),
            UnsetEnvironmentVariable(name='GDK_PIXBUF_MODULE_FILE'),
            UnsetEnvironmentVariable(name='GTK_IM_MODULE_FILE'),
            gazebo,
            bridge,
            robot_state_publisher,
            spawn_robot,
            RegisterEventHandler(
                OnProcessExit(target_action=spawn_robot, on_exit=[unpause])
            ),
            RegisterEventHandler(
                OnProcessExit(target_action=unpause, on_exit=[spawn_controllers])
            ),
            rviz,
        ]
    )
