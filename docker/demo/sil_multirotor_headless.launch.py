"""Headless multirotor SIL simulation: the upstream multirotor_standalone launch without RViz."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('rosflight_sim')
    dynamics_param_file = PathJoinSubstitution([share, 'params', 'multirotor_dynamics.yaml'])

    common_nodes = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([share, 'launch', 'common_nodes_standalone.launch.py'])
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'use_vimfly': 'false',
            'dynamics_param_file': dynamics_param_file,
        }.items(),
    )

    forces_and_moments = Node(
        package='rosflight_sim',
        executable='multirotor_forces_and_moments',
        name='multirotor_forces_and_moments',
        output='screen',
        parameters=[dynamics_param_file],
    )

    dynamics = Node(
        package='rosflight_sim',
        executable='standalone_dynamics',
        name='standalone_dynamics',
        output='screen',
        parameters=[dynamics_param_file],
    )

    return LaunchDescription([common_nodes, forces_and_moments, dynamics])
