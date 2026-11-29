from launch import LaunchDescription
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

def generate_launch_description():
    cam_params = os.path.join(
        get_package_share_directory('nao_camera'), 'config', 'camera_params.yaml')

    return LaunchDescription([
        Node(
            package='nao_camera', 
            executable='camera_top_node', 
            parameters=[cam_params],
            name = 'camera_top_node',
            ),

        Node(
            package='nao_camera', 
            executable='camera_bottom_node', 
            parameters=[cam_params],
            name = 'camera_bottom_node'
            ),
    ])