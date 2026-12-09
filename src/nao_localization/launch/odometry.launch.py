from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="nao_localization",
            executable="ground_tf",
            name="ground_tf",
            output="screen"
        ),
        Node(
            package="nao_localization",
            executable="nao_odometry",
            name="nao_odometry",
            output="screen",
            parameters=[{
                "odom_frame": "odom",
                "base_frame": "base_link",
                "left_foot_frame": "l_sole",
                "right_foot_frame": "r_sole",
                "fsr_topic": "/sensors/fsr",
                "contact_threshold": 3.0,
                "update_rate": 50.0,
                "fsr_timeout": 0.25,
                "publish_tf": True
            }]
        )
    ])