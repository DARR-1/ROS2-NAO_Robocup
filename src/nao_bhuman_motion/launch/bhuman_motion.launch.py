"""B-Human's Motion thread as a ROS 2 node: /motion/command, /motion/cmd_vel -> /effectors/*, /motion/odom.

    ros2 launch nao_bhuman_motion bhuman_motion.launch.py            # real NAO (nao_lola)
    ros2 launch nao_bhuman_motion bhuman_motion.launch.py sim:=true  # Webots (nao_webots)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def node(condition, simulated, accelerometer_sign):
    return Node(
        package="nao_bhuman_motion",
        executable="bhuman_motion_node",
        name="bhuman_motion",
        output="screen",
        condition=condition,
        parameters=[{
            "simulated": simulated,
            "head_name": LaunchConfiguration("head_name"),
            "body_name": LaunchConfiguration("body_name"),
            "accelerometer_sign": accelerometer_sign,
            "fsr_scale": LaunchConfiguration("fsr_scale"),
            "publish_effectors": LaunchConfiguration("publish_effectors"),
            "require_heartbeat": LaunchConfiguration("require_heartbeat"),
            "publish_tf": LaunchConfiguration("publish_tf"),
            "cmd_vel_timeout": LaunchConfiguration("cmd_vel_timeout"),
        }],
    )


def generate_launch_description():
    sim = LaunchConfiguration("sim")
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="false",
                              description="true for Webots, false for the real NAO"),
        DeclareLaunchArgument("head_name", default_value="Default",
                              description="Config/Robots/<name>/ with this robot's calibration"),
        DeclareLaunchArgument("body_name", default_value="Default"),
        DeclareLaunchArgument("fsr_scale", default_value="1.0",
                              description="Factor from the FSR topic's unit to kg"),
        DeclareLaunchArgument("publish_effectors", default_value="true",
                              description="false: do not move the robot, only publish status"),
        DeclareLaunchArgument("require_heartbeat", default_value="true",
                              description="Real robot: sit down if /motion/command stops for 4 s"),
        DeclareLaunchArgument("publish_tf", default_value="false",
                              description="Publish odom -> base_link (turn off nao_odometry's TF then)"),
        DeclareLaunchArgument("cmd_vel_timeout", default_value="0.5",
                              description="Stand when /motion/cmd_vel stops for this long (s)"),
        # LoLA reports gravity as -9.8 on z; B-Human wants +9.8.
        node(UnlessCondition(sim), False, [-1.0, -1.0, -1.0]),
        # nao_webots publishes the IMU like LoLA, so the signs are the same as on the real NAO.
        node(IfCondition(sim), True, [-1.0, -1.0, -1.0]),
    ])
