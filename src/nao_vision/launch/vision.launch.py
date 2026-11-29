import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.conditions import UnlessCondition
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node


def generate_launch_description():
    sim = LaunchConfiguration('sim')

    vision_params = os.path.join(
        get_package_share_directory('nao_vision'), 'config', 'vision_params.yaml')

    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nao_camera'), 'launch', 'camera.launch.py'
            ])
        ),
        condition=UnlessCondition(sim),   # solo cámaras reales si sim:=false
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'sim',
            default_value='false',
            description='true = usar Webots, false = robot real'),

        camera_launch,

        Node(
            package='nao_vision',
            executable='color_ball_detector',
            name='color_ball_detector',
            parameters=[vision_params, {'use_sim_time': sim}],
        ),
        Node(
            package='nao_vision',
            executable='line_detector',
            name='line_detector',
            parameters=[vision_params, {'use_sim_time': sim}],
        ),
        Node(
                    package='nao_localization',
                    executable='ground_tf',
                    name='ground_tf',
        ),
    ])