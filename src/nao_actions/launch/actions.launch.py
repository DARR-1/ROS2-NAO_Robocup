import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.conditions import UnlessCondition
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    sim = LaunchConfiguration('sim').perform(context).lower() == 'true'

    if sim:
        launch_file = PathJoinSubstitution([
            FindPackageShare('nao_webots'), 'launch', 'webots.launch.py'
        ])
    else:
        launch_file = PathJoinSubstitution([
            FindPackageShare('nao_lola'), 'launch', 'start.launch.py'
        ])

    walk_config = os.path.join(
        get_package_share_directory('nao_walk'), 'config', 'walk.yaml'
    )

    walk_node = Node(
        package='nao_walk',
        executable='walk_node',
        name='walk_node',
        output='screen',
        parameters=[
            walk_config,
            {'control_period': 0.02 if sim else 0.012},
        ],
    )

    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file)),
        walk_node,
    ]

def generate_launch_description():
    sim = LaunchConfiguration('sim')

    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nao_vision'), 'launch', 'vision.launch.py'
            ])
        ),
        launch_arguments={
                'sim': sim,
            }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false', description='Correr en Webots'),
        OpaqueFunction(function=launch_setup),
        Node(
            package='nao_actions', 
            executable='action_manager', 
            name = 'action_server',
            output='screen',
            ),
        Node(
            package='nao_keys',
            executable='keys_node',
            name='keys_node',
            output='screen',
            parameters=[{
                'multi_press_timeout': 0.5,
                'publish_rate': 50.0,
            }],
        ),
        vision
    ])