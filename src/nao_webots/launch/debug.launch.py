from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    nao_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nao_description'), 'launch', 'display.launch.py'
            ])
        ),
    )
    webots_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('nao_webots'), 'launch', 'webots.launch.py'
                ])
            ),
        )

    return LaunchDescription([
        nao_description_launch,
        webots_launch
    ])