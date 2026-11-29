import os
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch.conditions import UnlessCondition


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

    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file))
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
        Node(
                    package='nao_walk',
                    executable='walk_node',
                    name='walk_node',
                    output='screen',
                    parameters=[{
                        'multi_press_timeout': 0.5,
                        'publish_rate': 50.0,
                    }],
                ),
        vision
    ])