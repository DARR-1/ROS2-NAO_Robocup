import rclpy
from rclpy.node import Node
import pinocchio as pin
from pinocchio.visualize import MeshcatVisualizer
import meshcat.geometry as g
import meshcat.transformations as tf
import nao_lola_command_msgs.msg as lola_command_msgs
from geometry_msgs.msg import PointStamped

class NaoDescriptionManager(Node):
    def __init__(self):
        super().__init__('nao_description_manager')
        self.get_logger().info('Nao Description Manager node has been started.')

        self.visualize_nao_model()

        self.create_subscribers()
        self.create_publishers()

        self.timer = self.create_timer(1.0, self.timer_callback)

        self.actuators = {
            'HeadYaw': 0.0,
        }

    def create_subscribers(self):
        self.joint_positions_subscriber = self.create_subscription(
            lola_command_msgs.JointPositions,
            '/effectors/joint_positions',
            self.handle_subscribers_callback,
            10
        )

    def create_publishers(self):
        self.CoM_publisher = self.create_publisher(
            PointStamped,
            '/CoM',
            10
        )

        self.l_foot_publisher = self.create_publisher(
            PointStamped,
            '/l_foot',
            10
        )

        self.r_foot_publisher = self.create_publisher(
            PointStamped,
            '/r_foot',
            10
        )

    def handle_subscribers_callback(self, msg):
        joint_id = self.model.getJointId('HeadYaw')
        self.q[self.model.joints[joint_id].idx_q] = msg.positions[0]
        print(f"Received joint positions: {msg.positions}")

    def visualize_nao_model(self):
        self.model, collision_model, visual_model = pin.buildModelsFromUrdf("src/nao_description/urdf/nao.urdf", package_dirs=["/home/andre/nao_ws/src"])

        self.data = self.model.createData()

        self.viz = MeshcatVisualizer(self.model, collision_model, visual_model)
        self.viz.initViewer(open=True)
        self.viz.loadViewerModel()
        
        self.q = pin.neutral(self.model)
        print(self.model.names)
        
        self.viz.display(self.q)


    def timer_callback(self):
        pin.forwardKinematics(self.model, self.data, self.q)
        pin.updateFramePlacements(self.model, self.data)

        stamp = self.get_clock().now().to_msg()

        self.publish_frame_pos('l_sole', self.l_foot_publisher, stamp)
        self.publish_frame_pos('r_sole', self.r_foot_publisher, stamp)

        com = self.compute_center_of_mass()

        msg = PointStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'torso'
        msg.point.x = float(com[0])
        msg.point.y = float(com[1])
        msg.point.z = float(com[2])
        self.CoM_publisher.publish(msg)

        self.viz.viewer["com"].set_object(g.Sphere(0.05), g.MeshLambertMaterial(color=0xff0000, opacity=0.9))

        self.viz.viewer['com'].set_transform(
            tf.translation_matrix(com)
        )

        self.viz.display(self.q)

    def compute_center_of_mass(self):
        com = pin.centerOfMass(self.model, self.data, self.q)
        return com.copy()

    def publish_frame_pos(self, frame_name, publisher, stamp):
        frame_id = self.model.getFrameId(frame_name)
        oMf = self.data.oMf[frame_id]

        msg = PointStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'torso'

        msg.point.x = float(oMf.translation[0])
        msg.point.y = float(oMf.translation[1])
        msg.point.z = float(oMf.translation[2])

        publisher.publish(msg)


def main():
    rclpy.init()
    node = NaoDescriptionManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("Nao Description Manager node has been stopped.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()