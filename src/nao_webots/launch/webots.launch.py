import os
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.utils import controller_url_prefix

# AJUSTA ESTE VALOR
WORLD_FILE = 'nao_demo.wbt'   # archivo dentro de nao_webots/worlds/

PACKAGE_NAME = 'nao_webots'
ROBOT_NAME = 'NAO'


def generate_launch_description():
    package_dir = get_package_share_directory(PACKAGE_NAME)

    # Webots con tu mundo
    webots = WebotsLauncher(
        world=os.path.join(package_dir, 'worlds', WORLD_FILE),
        ros2_supervisor=False,
    )

    # Tu nodo como controlador extern del robot NAO
    nao_driver = Node(
        package=PACKAGE_NAME,
        executable='nao_driver',
        output='screen',
        parameters=[{'publish_joint_states': True}],
        remappings=[('sensors/joint_states', 'joint_states')],
        additional_env={
            'WEBOTS_CONTROLLER_URL': controller_url_prefix() + ROBOT_NAME,
            'WEBOTS_HOME': '/root/.ros/webotsR2025a/webots',
            },
    )

    return LaunchDescription([
        webots,
        nao_driver,
        # Si Webots se cierra, cierra todo el launch
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=webots,
                on_exit=[EmitEvent(event=Shutdown())],
            )
        ),
    ])