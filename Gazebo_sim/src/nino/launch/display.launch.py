"""Show Nino in RViz with joint sliders (no Gazebo)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import UnsetEnvironmentVariable
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nino_share = get_package_share_directory('nino')
    model_path = os.path.join(nino_share, 'urdf', 'nino.urdf.xacro')
    description = ParameterValue(
        Command(['xacro ', model_path, ' sim:=false']), value_type=str
    )

    return LaunchDescription(
        [
            UnsetEnvironmentVariable(name='GTK_PATH'),
            UnsetEnvironmentVariable(name='GTK_EXE_PREFIX'),
            UnsetEnvironmentVariable(name='GTK_MODULES'),
            UnsetEnvironmentVariable(name='GTK3_MODULES'),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[{'robot_description': description}],
            ),
            Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                arguments=['-d', os.path.join(nino_share, 'rviz', 'nino.rviz')],
            ),
        ]
    )
