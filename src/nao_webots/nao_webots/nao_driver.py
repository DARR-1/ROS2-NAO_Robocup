import math

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from controller import Robot
import nao_lola_sensor_msgs.msg as lola_sensor_msgs
import nao_lola_command_msgs.msg as lola_command_msgs
import sensor_msgs.msg as sensor_msgs
import geometry_msgs.msg as geometry_msgs


class NaoDriver(Node):
    def __init__(self):
        super().__init__('nao_driver')
        self.get_logger().info('NaoDriver node has been started.')

        self.robot = Robot()
        self.dt = int(self.robot.getBasicTimeStep())

        self.declare_parameter('publish_imu', False)
        self.declare_parameter('publish_joint_states', False)
        # Where the torso really is in the simulated world (GPS + torso
        # inertial unit), to check odometry against.
        self.declare_parameter('publish_ground_truth', True)

        # Parametros de camara (mismos nombres que los nodos de las camaras reales)
        self.declare_parameter('publish_raw', False)
        self.declare_parameter('publish_compressed', True)
        self.declare_parameter('jpeg_quality', 80)
        # La camara de Webots se refresca cada N pasos de simulacion
        # (nao_demo usa 4 * time_step).
        self.declare_parameter('camera_period_steps', 4)

        self.create_sensors()
        self.create_cameras()
        self.create_actuators()

        self.create_publishers()
        self.ground_truth_publisher = None
        self.gps = self.robot.getDevice("gps")
        if self.get_parameter('publish_ground_truth').value and self.gps is not None:
            self.gps.enable(self.dt)
            self.ground_truth_publisher = self.create_publisher(
                geometry_msgs.PoseStamped, 'sim/ground_truth_pose', 10)
        self.create_subscribers()
        self.create_camera_publishers()

        self.step_count = 0

    # ------------------------------------------------------------------
    # Camaras
    # ------------------------------------------------------------------
    def create_cameras(self):
        """Obtiene y habilita CameraTop y CameraBottom de Webots."""
        self.camera_period_steps = max(
            1, int(self.get_parameter('camera_period_steps').value))
        period_ms = self.dt * self.camera_period_steps

        # clave -> (nombre del device en Webots, frame_id igual al de las camaras reales)
        definitions = {
            'top': ('CameraTop', 'CameraTop_optical_frame'),
            'bottom': ('CameraBottom', 'CameraBottom_optical_frame'),
        }

        self.cameras = {}
        for key, (device_name, frame_id) in definitions.items():
            device = self.robot.getDevice(device_name)
            if device is None:
                self.get_logger().error(f'No se encontro el device {device_name}')
                continue

            device.enable(period_ms)

            width = device.getWidth()
            height = device.getHeight()

            # Intrinsecos a partir del FOV horizontal de Webots (pixeles cuadrados).
            fx = (width / 2.0) / math.tan(device.getFov() / 2.0)
            fy = fx
            cx = width / 2.0
            cy = height / 2.0

            self.cameras[key] = {
                'device': device,
                'frame_id': frame_id,
                'width': width,
                'height': height,
                'K': [fx, 0.0, cx,
                      0.0, fy, cy,
                      0.0, 0.0, 1.0],
                'P': [fx, 0.0, cx, 0.0,
                      0.0, fy, cy, 0.0,
                      0.0, 0.0, 1.0, 0.0],
            }
            self.get_logger().info(
                f'Camara {key}: {device_name} {width}x{height}, '
                f'fx={fx:.1f}, refresco cada {period_ms} ms')

    def create_camera_publishers(self):
        """Mismos topicos y QoS que los nodos de las camaras reales."""
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.publish_raw = self.get_parameter('publish_raw').value
        self.publish_compressed = self.get_parameter('publish_compressed').value
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)

        for key, cam in self.cameras.items():
            cam['info_pub'] = self.create_publisher(
                sensor_msgs.CameraInfo, f'/camera/{key}/camera_info', qos)

            cam['raw_pub'] = None
            if self.publish_raw:
                cam['raw_pub'] = self.create_publisher(
                    sensor_msgs.Image, f'/camera/{key}/image_raw', qos)

            cam['comp_pub'] = None
            if self.publish_compressed:
                cam['comp_pub'] = self.create_publisher(
                    sensor_msgs.CompressedImage,
                    f'/camera/{key}/image_raw/compressed', qos)

    def make_camera_info(self, cam, stamp):
        info = sensor_msgs.CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = cam['frame_id']
        info.width = cam['width']
        info.height = cam['height']
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = cam['K']
        info.r = [1.0, 0.0, 0.0,
                  0.0, 1.0, 0.0,
                  0.0, 0.0, 1.0]
        info.p = cam['P']
        return info

    def publish_cameras(self):
        # Solo hay imagen nueva cada camera_period_steps pasos
        if self.step_count % self.camera_period_steps != 0:
            return

        stamp = self.get_clock().now().to_msg()

        for cam in self.cameras.values():
            raw = cam['device'].getImage()
            if raw is None:
                continue

            w, h = cam['width'], cam['height']

            # Webots entrega BGRA; nos quedamos con BGR (igual que bgr8 de OpenCV).
            frame = np.frombuffer(raw, np.uint8).reshape((h, w, 4))[:, :, :3]
            frame = np.ascontiguousarray(frame)

            # CameraInfo siempre
            cam['info_pub'].publish(self.make_camera_info(cam, stamp))

            # RAW
            raw_pub = cam['raw_pub']
            if raw_pub is not None and raw_pub.get_subscription_count() > 0:
                msg = sensor_msgs.Image()
                msg.header.stamp = stamp
                msg.header.frame_id = cam['frame_id']
                msg.height = h
                msg.width = w
                msg.encoding = 'bgr8'
                msg.is_bigendian = False
                msg.step = w * 3
                msg.data = frame.tobytes()
                raw_pub.publish(msg)

            # JPEG comprimido
            comp_pub = cam['comp_pub']
            if comp_pub is not None and comp_pub.get_subscription_count() > 0:
                ok, buf = cv2.imencode(
                    '.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
                if ok:
                    msg = sensor_msgs.CompressedImage()
                    msg.header.stamp = stamp
                    msg.header.frame_id = cam['frame_id']
                    msg.format = 'jpeg'
                    msg.data = buf.tobytes()
                    comp_pub.publish(msg)

    # ------------------------------------------------------------------
    # Publishers / subscribers originales
    # ------------------------------------------------------------------
    def create_publishers(self):
        self.nao_publishers = {
            # NamePub, Publisher
            'accelerometer': self.create_publisher(lola_sensor_msgs.Accelerometer, "sensors/accelerometer", 10),
            'angle': self.create_publisher(lola_sensor_msgs.Angle, "sensors/angle", 10),
            'buttons': self.create_publisher(lola_sensor_msgs.Buttons, "sensors/buttons", 10),
            'fsr': self.create_publisher(lola_sensor_msgs.FSR, "sensors/fsr", 10),
            'gyroscope': self.create_publisher(lola_sensor_msgs.Gyroscope, "sensors/gyroscope", 10),
            'joint_positions': self.create_publisher(lola_sensor_msgs.JointPositions, "sensors/joint_positions", 10),
            'joint_stiffnesses': self.create_publisher(lola_sensor_msgs.JointStiffnesses, "sensors/joint_stiffnesses", 10),
            'joint_temperatures': self.create_publisher(lola_sensor_msgs.JointTemperatures, "sensors/joint_temperatures", 10),
            'joint_currents': self.create_publisher(lola_sensor_msgs.JointCurrents, "sensors/joint_currents", 10),
            'joint_statuses': self.create_publisher(lola_sensor_msgs.JointStatuses, "sensors/joint_statuses", 10),
            'sonar': self.create_publisher(lola_sensor_msgs.Sonar, "sensors/sonar", 10),
            'touch': self.create_publisher(lola_sensor_msgs.Touch, "sensors/touch", 10),
            'battery': self.create_publisher(lola_sensor_msgs.Battery, "sensors/battery", 10),
            'robot_config': self.create_publisher(lola_sensor_msgs.RobotConfig, "sensors/robot_config", 10),

            # The following topics are available depending on parameters
            **({'imu': self.create_publisher(sensor_msgs.Imu, "sensors/imu", 10)}
               if self.get_parameter('publish_imu').value else {}),

            **({'joint_states': self.create_publisher(sensor_msgs.JointState, "sensors/joint_states", 10)}
               if self.get_parameter('publish_joint_states').value else {}),
        }

    def create_subscribers(self):
        self.nao_subscribers = {
            # NameSub, Subscriber
            'joint_positions':
                self.create_subscription(
                    lola_command_msgs.JointPositions,
                    "effectors/joint_positions",
                    self.joint_positions_callback,
                    10
                ),
            'joint_stiffnesses':
                self.create_subscription(
                    lola_command_msgs.JointStiffnesses,
                    "effectors/joint_stiffnesses",
                    self.joint_stiffnesses_callback,
                    10
                ),
            'chest_led':
                self.create_subscription(
                    lola_command_msgs.ChestLed,
                    "effectors/chest_led",
                    self.chest_led_callback,
                    10
                ),
            'left_ear_leds':
                self.create_subscription(
                    lola_command_msgs.LeftEarLeds,
                    "effectors/left_ear_leds",
                    self.left_ear_leds_callback,
                    10
                ),
            'right_ear_leds':
                self.create_subscription(
                    lola_command_msgs.RightEarLeds,
                    "effectors/right_ear_leds",
                    self.right_ear_leds_callback,
                    10
                ),
            'left_eye_leds':
                self.create_subscription(
                    lola_command_msgs.LeftEyeLeds,
                    "effectors/left_eye_leds",
                    self.left_eye_leds_callback,
                    10
                ),
            'right_eye_leds':
                self.create_subscription(
                    lola_command_msgs.RightEyeLeds,
                    "effectors/right_eye_leds",
                    self.right_eye_leds_callback,
                    10
                ),
            'left_foot_led':
                self.create_subscription(
                    lola_command_msgs.LeftFootLed,
                    "effectors/left_foot_led",
                    self.left_foot_led_callback,
                    10
                ),
            'right_foot_led':
                self.create_subscription(
                    lola_command_msgs.RightFootLed,
                    "effectors/right_foot_led",
                    self.right_foot_led_callback,
                    10
                ),
            'head_leds':
                self.create_subscription(
                    lola_command_msgs.HeadLeds,
                    "effectors/head_leds",
                    self.head_leds_callback,
                    10
                ),
            'sonar_usage':
                self.create_subscription(
                    lola_command_msgs.SonarUsage,
                    "effectors/sonar_usage",
                    self.sonar_usage_callback,
                    10
                ),
        }

    def create_sensors(self):
        # Accelerometer
        self.accelerometer = self.robot.getDevice("accelerometer")
        self.accelerometer.enable(self.dt)

        # Inertial Unit
        # The Nao proto's own "inertial unit" and "gyro" do not give what LoLA
        # gives: the inertial unit is mounted rotated (roll is -pi when
        # upright) and the gyro has no z axis (NaN). The worlds of this package
        # therefore add a "torso inertial unit" and a 3-axis "torso gyro",
        # aligned with the torso, in the robot's bodySlot. The proto's devices
        # are only a fallback for worlds without them.
        self.inertial_unit = self.robot.getDevice("torso inertial unit")
        if self.inertial_unit is None:
            self.get_logger().warn(
                'No "torso inertial unit" in the bodySlot of the NAO: '
                '/sensors/angle will not be the torso roll/pitch.')
            self.inertial_unit = self.robot.getDevice("inertial unit")
        self.inertial_unit.enable(self.dt)

        # Buttons
        self.left_foot_bumper_left = self.robot.getDevice("LFoot/Bumper/Left")
        self.left_foot_bumper_left.enable(self.dt)

        self.left_foot_bumper_right = self.robot.getDevice("LFoot/Bumper/Right")
        self.left_foot_bumper_right.enable(self.dt)

        self.right_foot_bumper_left = self.robot.getDevice("RFoot/Bumper/Left")
        self.right_foot_bumper_left.enable(self.dt)

        self.right_foot_bumper_right = self.robot.getDevice("RFoot/Bumper/Right")
        self.right_foot_bumper_right.enable(self.dt)

        # FSR
        self.left_foot_fsr = self.robot.getDevice("LFsr")
        self.left_foot_fsr.enable(self.dt)

        self.right_foot_fsr = self.robot.getDevice("RFsr")
        self.right_foot_fsr.enable(self.dt)

        # Gyroscope
        self.gyroscope = self.robot.getDevice("torso gyro")
        if self.gyroscope is None:
            self.get_logger().warn(
                'No "torso gyro" in the bodySlot of the NAO: /sensors/gyroscope z will be 0.')
            self.gyroscope = self.robot.getDevice("gyro")
        self.gyroscope.enable(self.dt)

        # Joint Positions
        self.joint_positions = [
            # 0 - 1: Head
            self.robot.getDevice("HeadYawS"),
            self.robot.getDevice("HeadPitchS"),

            # 2 - 6: Left Arm
            self.robot.getDevice("LShoulderPitchS"),
            self.robot.getDevice("LShoulderRollS"),
            self.robot.getDevice("LElbowYawS"),
            self.robot.getDevice("LElbowRollS"),
            self.robot.getDevice("LWristYawS"),

            # 7 - 12: Left Leg
            self.robot.getDevice("LHipYawPitchS"),
            self.robot.getDevice("LHipRollS"),
            self.robot.getDevice("LHipPitchS"),
            self.robot.getDevice("LKneePitchS"),
            self.robot.getDevice("LAnklePitchS"),
            self.robot.getDevice("LAnkleRollS"),

            # 13 - 17: Right Leg
            self.robot.getDevice("RHipRollS"),
            self.robot.getDevice("RHipPitchS"),
            self.robot.getDevice("RKneePitchS"),
            self.robot.getDevice("RAnklePitchS"),
            self.robot.getDevice("RAnkleRollS"),

            # 18 - 22: Right Arm
            self.robot.getDevice("RShoulderPitchS"),
            self.robot.getDevice("RShoulderRollS"),
            self.robot.getDevice("RElbowYawS"),
            self.robot.getDevice("RElbowRollS"),
            self.robot.getDevice("RWristYawS"),

            # 23 - 24: Hands
            # Representante de cada mano
            self.robot.getDevice("LPhalanx1S"),
            self.robot.getDevice("RPhalanx1S"),
        ]

        self.joint_names = [
            "HeadYaw", "HeadPitch",
            "LShoulderPitch", "LShoulderRoll", "LElbowYaw", "LElbowRoll", "LWristYaw",
            "LHipYawPitch", "LHipRoll", "LHipPitch", "LKneePitch", "LAnklePitch", "LAnkleRoll",
            "RHipRoll", "RHipPitch", "RKneePitch", "RAnklePitch", "RAnkleRoll",
            "RShoulderPitch", "RShoulderRoll", "RElbowYaw", "RElbowRoll", "RWristYaw",
            "LHand", "RHand",
        ]

        for sensor in self.joint_positions:
            sensor.enable(self.dt)

        # Sonar
        self.sonar_left = self.robot.getDevice("Sonar/Left")
        self.sonar_left.enable(self.dt)

        self.sonar_right = self.robot.getDevice("Sonar/Right")
        self.sonar_right.enable(self.dt)

    def create_actuators(self):
        self.motors = [
            # 0 - 1: Head
            self.robot.getDevice("HeadYaw"),
            self.robot.getDevice("HeadPitch"),

            # 2 - 6: Left Arm
            self.robot.getDevice("LShoulderPitch"),
            self.robot.getDevice("LShoulderRoll"),
            self.robot.getDevice("LElbowYaw"),
            self.robot.getDevice("LElbowRoll"),
            self.robot.getDevice("LWristYaw"),

            # 7 - 12: Left Leg
            self.robot.getDevice("LHipYawPitch"),
            self.robot.getDevice("LHipRoll"),
            self.robot.getDevice("LHipPitch"),
            self.robot.getDevice("LKneePitch"),
            self.robot.getDevice("LAnklePitch"),
            self.robot.getDevice("LAnkleRoll"),

            # 13 - 17: Right Leg
            self.robot.getDevice("RHipRoll"),
            self.robot.getDevice("RHipPitch"),
            self.robot.getDevice("RKneePitch"),
            self.robot.getDevice("RAnklePitch"),
            self.robot.getDevice("RAnkleRoll"),

            # 18 - 22: Right Arm
            self.robot.getDevice("RShoulderPitch"),
            self.robot.getDevice("RShoulderRoll"),
            self.robot.getDevice("RElbowYaw"),
            self.robot.getDevice("RElbowRoll"),
            self.robot.getDevice("RWristYaw"),

            # 23: Left Hand
            self.robot.getDevice("LPhalanx1"),

            # 24: Right Hand
            self.robot.getDevice("RPhalanx1"),
        ]

        for motor in self.motors:
            motor.enableTorqueFeedback(self.dt)

        # The real NAO has one HipYawPitch motor for both legs (LoLA only
        # knows LHipYawPitch); Webots' NAO has two. RHipYawPitch follows
        # LHipYawPitch.
        self.r_hip_yaw_pitch = self.robot.getDevice("RHipYawPitch")

        # Stiffness (0..1) as on LoLA: it limits the motor's torque, 0 is limp.
        # The motors keep full torque until the first stiffness command.
        self.max_torques = [motor.getMaxTorque() for motor in self.motors]
        self.joint_stiffnesses = [0.0] * len(self.motors)

        self.chest_led = self.robot.getDevice("ChestBoard/Led")

        self.left_ear_leds = self.robot.getDevice("Ears/Led/Left")
        self.right_ear_leds = self.robot.getDevice("Ears/Led/Right")

        self.left_eye_leds = self.robot.getDevice("Face/Led/Left")
        self.right_eye_leds = self.robot.getDevice("Face/Led/Right")

        self.left_foot_led = self.robot.getDevice("LFoot/Led")
        self.right_foot_led = self.robot.getDevice("RFoot/Led")

        self.head_leds = self.robot.getDevice("Head/Leds")

    def run(self):
        while self.robot.step(self.dt) != -1:
            self.step_count += 1
            # Handle every message that arrived during the step (e.g. joint
            # positions and stiffnesses of a frame), not just one: spin_once
            # runs a single callback and returns at once when there is none.
            for _ in range(20):
                rclpy.spin_once(self, timeout_sec=0)
            self.publish_sensors()
            self.publish_ground_truth()
            self.publish_cameras()

    def torso_tilt(self):
        """Torso tilt (rad) about x (roll) and y (pitch, positive leaning forward).

        Equal to roll and pitch for small tilts, but taken from the rotation
        vector of the tilt instead of Euler angles: Euler roll jumps by pi
        when the pitch passes 90 deg (falling on the back or front), and
        B-Human, in simulation, takes such a jump for the robot being moved
        and resets its orientation estimate to upright.
        """
        qx, qy, qz, qw = self.inertial_unit.getQuaternion()[:4]
        # World up in the torso frame: last row of the rotation matrix.
        ux = 2.0 * (qx * qz - qw * qy)
        uy = 2.0 * (qy * qz + qw * qx)
        uz = 1.0 - 2.0 * (qx * qx + qy * qy)
        # Rotation from that vector to the torso's z axis: axis up x z = (uy, -ux, 0).
        sin_angle = math.hypot(ux, uy)
        if sin_angle < 1e-9:
            return 0.0, 0.0
        angle = math.atan2(sin_angle, uz)
        return uy / sin_angle * angle, -ux / sin_angle * angle

    @staticmethod
    def foot_fsr_kg(sensor):
        """The 4 FSRs of a foot in kg (like LoLA): front left, front right, back left, back right.

        Webots' NAO has one 3D force sensor per foot (N). The split into the
        four FSRs uses the coefficients of Webots' nao_demo controller, which
        Cyberbotics calibrated against the real robot.
        """
        fx, fy, fz = sensor.getValues()[:3]  # force-3d sensor: x, y, z
        front_left = fz / 3.4 + 1.5 * fx + 1.15 * fy
        front_right = fz / 3.4 + 1.5 * fx - 1.15 * fy
        back_right = fz / 3.4 - 1.5 * fx - 1.15 * fy
        back_left = fz / 3.4 - 1.5 * fx + 1.15 * fy
        return tuple(min(max(v, 0.0), 25.0) / 9.81
                     for v in (front_left, front_right, back_left, back_right))

    def joint_positions_callback(self, msg):
        for index, position in zip(msg.indexes, msg.positions):
            self.motors[index].setPosition(position)
            if index == 7 and self.r_hip_yaw_pitch is not None:
                self.r_hip_yaw_pitch.setPosition(position)

    def joint_stiffnesses_callback(self, msg):
        for index, stiffness in zip(msg.indexes, msg.stiffnesses):
            stiffness = min(max(stiffness, 0.0), 1.0)
            self.joint_stiffnesses[index] = stiffness
            self.motors[index].setAvailableTorque(stiffness * self.max_torques[index])
            if index == 7 and self.r_hip_yaw_pitch is not None:
                self.r_hip_yaw_pitch.setAvailableTorque(
                    stiffness * self.r_hip_yaw_pitch.getMaxTorque())

    def chest_led_callback(self, msg):
        r = int(max(0.0, min(1.0, msg.r)) * 255)
        g = int(max(0.0, min(1.0, msg.g)) * 255)
        b = int(max(0.0, min(1.0, msg.b)) * 255)
        self.chest_led.set((r << 16) | (g << 8) | b)

    def left_ear_leds_callback(self, msg):
        print(f"Left ear LEDs: {msg}")

    def right_ear_leds_callback(self, msg):
        print(f"Right ear LEDs: {msg}")

    def left_eye_leds_callback(self, msg):
        print(f"Left eye LEDs: {msg}")

    def right_eye_leds_callback(self, msg):
        print(f"Right eye LEDs: {msg}")

    def left_foot_led_callback(self, msg):
        print(f"Left foot LED: {msg}")

    def right_foot_led_callback(self, msg):
        print(f"Right foot LED: {msg}")

    def head_leds_callback(self, msg):
        print(f"Head LEDs: {msg}")

    def sonar_usage_callback(self, msg):
        print(f"Sonar usage: {msg}")

    def publish_ground_truth(self):
        if self.ground_truth_publisher is None:
            return
        msg = geometry_msgs.PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.gps.getValues()[:3]
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = self.inertial_unit.getQuaternion()[:4]
        self.ground_truth_publisher.publish(msg)

    def publish_sensors(self):
        for name, nao_publisher in self.nao_publishers.items():
            match name:
                case 'accelerometer':
                    msg = lola_sensor_msgs.Accelerometer()
                    # LoLA's accelerometer reads the negated acceleration of the
                    # torso (z about -9.8 upright). The Nao proto's accelerometer
                    # is mounted rotated 180 deg about x, so only x must be negated.
                    x, y, z = self.accelerometer.getValues()[:3]
                    msg.x = -x
                    msg.y = y
                    msg.z = z
                case 'angle':
                    msg = lola_sensor_msgs.Angle()
                    msg.x, msg.y = self.torso_tilt()
                case 'buttons':
                    msg = lola_sensor_msgs.Buttons()
                    msg.chest = False
                    msg.l_foot_bumper_left = self.left_foot_bumper_left.getValue() == 1.0
                    msg.l_foot_bumper_right = self.left_foot_bumper_right.getValue() == 1.0
                    msg.r_foot_bumper_left = self.right_foot_bumper_left.getValue() == 1.0
                    msg.r_foot_bumper_right = self.right_foot_bumper_right.getValue() == 1.0
                case 'fsr':
                    msg = lola_sensor_msgs.FSR()
                    (msg.l_foot_front_left, msg.l_foot_front_right,
                     msg.l_foot_back_left, msg.l_foot_back_right) = self.foot_fsr_kg(self.left_foot_fsr)
                    (msg.r_foot_front_left, msg.r_foot_front_right,
                     msg.r_foot_back_left, msg.r_foot_back_right) = self.foot_fsr_kg(self.right_foot_fsr)
                case 'gyroscope':
                    msg = lola_sensor_msgs.Gyroscope()
                    x, y, z = self.gyroscope.getValues()[:3]
                    msg.x = x
                    msg.y = y
                    msg.z = 0.0 if math.isnan(z) else z
                case 'joint_positions':
                    msg = lola_sensor_msgs.JointPositions()

                    for i, sensor in enumerate(self.joint_positions):
                        msg.positions[i] = sensor.getValue()
                case 'joint_stiffnesses':
                    msg = lola_sensor_msgs.JointStiffnesses()
                    msg.stiffnesses = self.joint_stiffnesses
                case 'joint_temperatures':
                    msg = lola_sensor_msgs.JointTemperatures()
                    for i, motor in enumerate(self.motors):
                        msg.temperatures[i] = 24.0
                case 'joint_currents':
                    msg = lola_sensor_msgs.JointCurrents()
                    for i, motor in enumerate(self.motors):
                        msg.currents[i] = 0.0
                case 'joint_statuses':
                    msg = lola_sensor_msgs.JointStatuses()
                    msg.statuses = [0] * len(self.motors)
                case 'sonar':
                    msg = lola_sensor_msgs.Sonar()
                    msg.left = self.sonar_left.getValue()
                    msg.right = self.sonar_right.getValue()
                case 'touch':
                    msg = lola_sensor_msgs.Touch()
                    msg.head_front = False
                    msg.head_middle = False
                    msg.head_rear = False
                case 'battery':
                    msg = lola_sensor_msgs.Battery()
                    msg.charge = 100.0
                    msg.charging = False
                    msg.current = 0.0
                    msg.temperature = 25.0
                case 'robot_config':
                    msg = lola_sensor_msgs.RobotConfig()
                    msg.body_id = 'P0000073A07S94700012'
                    msg.body_version = '6.0.0'
                    msg.head_id = 'P0000074A05S93M00061'
                    msg.head_version = '6.0.0'
                case 'joint_states':
                    msg = sensor_msgs.JointState()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.name = self.joint_names
                    msg.position = [sensor.getValue() for sensor in self.joint_positions]
                case _:
                    print(f"Publisher for {name} not implemented yet.")
                    continue

            nao_publisher.publish(msg)


def main():
    rclpy.init()
    node = NaoDriver()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()