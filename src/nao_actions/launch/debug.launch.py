import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    
    nao_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nao_description'), 'launch', 'display.launch.py'
            ])
        ),
    )
    actions_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('nao_actions'), 'launch', 'actions.launch.py'
                ])
            ),
            launch_arguments={
                            'sim': sim,
                        }.items(),
        )


    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false', description='Correr en Webots'),
        nao_description_launch,
        actions_launch,
    ])