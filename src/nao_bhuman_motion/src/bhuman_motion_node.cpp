/**
 * ROS 2 node around nao_bhuman_motion::Runtime (B-Human's Motion thread).
 *
 * Reads /sensors/* (nao_lola or nao_webots), /motion/command and
 * /motion/cmd_vel, runs one B-Human Motion frame per /sensors/joint_positions
 * message and publishes
 *  - /effectors/joint_positions and /effectors/joint_stiffnesses (all 25 joints),
 *  - /motion/status (what MotionEngine executes),
 *  - /motion/fall_state (B-Human's fall detection),
 *  - /motion/odom and optionally the TF odom -> base_link (B-Human's odometry).
 *
 * All callbacks run on the node's single thread, which is what Runtime needs.
 */

#include "nao_bhuman_motion/runtime.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <nao_interfaces/msg/fall_state.hpp>
#include <nao_interfaces/msg/motion_command.hpp>
#include <nao_interfaces/msg/motion_status.hpp>
#include <nao_lola_command_msgs/msg/joint_positions.hpp>
#include <nao_lola_command_msgs/msg/joint_stiffnesses.hpp>
#include <nao_lola_sensor_msgs/msg/accelerometer.hpp>
#include <nao_lola_sensor_msgs/msg/angle.hpp>
#include <nao_lola_sensor_msgs/msg/battery.hpp>
#include <nao_lola_sensor_msgs/msg/buttons.hpp>
#include <nao_lola_sensor_msgs/msg/fsr.hpp>
#include <nao_lola_sensor_msgs/msg/gyroscope.hpp>
#include <nao_lola_sensor_msgs/msg/joint_currents.hpp>
#include <nao_lola_sensor_msgs/msg/joint_positions.hpp>
#include <nao_lola_sensor_msgs/msg/joint_statuses.hpp>
#include <nao_lola_sensor_msgs/msg/joint_temperatures.hpp>
#include <nao_lola_sensor_msgs/msg/touch.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

namespace lola = nao_lola_sensor_msgs::msg;
namespace lolaCommand = nao_lola_command_msgs::msg;
using nao_bhuman_motion::FallState;
using nao_bhuman_motion::JointCommand;
using nao_bhuman_motion::MotionCommand;
using nao_bhuman_motion::MotionStatus;
using nao_bhuman_motion::Odometry;
using nao_bhuman_motion::LolaSensors;
using nao_bhuman_motion::Runtime;

class BHumanMotionNode : public rclcpp::Node
{
public:
  BHumanMotionNode() : Node("bhuman_motion")
  {
    const std::string share = ament_index_cpp::get_package_share_directory("nao_bhuman_motion");

    Runtime::Options options;
    options.bhumanDir = declare_parameter("bhuman_dir", share + "/bhuman");
    options.threadsFile = declare_parameter("threads_file", share + "/config/motion_threads.cfg");
    options.headName = declare_parameter("head_name", std::string("Default"));
    options.bodyName = declare_parameter("body_name", std::string("Default"));
    options.simulated = declare_parameter("simulated", false);
    // LoLA on the real NAO reports gravity as -9.8 on z when upright, B-Human
    // expects +9.8 (its NaoProvider negates the accelerometer). nao_webots
    // publishes the IMU like LoLA, so Webots needs the same signs.
    copySigns(declare_parameter("accelerometer_sign", std::vector<double>{-1.0, -1.0, -1.0}), options.accSign);
    copySigns(declare_parameter("gyroscope_sign", std::vector<double>{1.0, 1.0, 1.0}), options.gyroSign);
    copySigns(declare_parameter("angle_sign", std::vector<double>{1.0, 1.0}), options.angleSign);
    // B-Human expects kg per FSR. nao_lola publishes kg; a simulator may publish N.
    fsrScale = static_cast<float>(declare_parameter("fsr_scale", 1.0));
    // Each /motion/command is a heartbeat: on the real robot, B-Human sits down
    // when none arrives for 4 s. Set to false to keep the robot doing its last
    // command without a behavior (for tests only).
    options.requireHeartbeat = declare_parameter("require_heartbeat", true);
    // False: compute everything but leave /effectors/* to someone else.
    publishEffectors = declare_parameter("publish_effectors", true);
    // /motion/cmd_vel: without a new message for this long, the robot stands.
    cmdVelTimeout = rclcpp::Duration::from_seconds(declare_parameter("cmd_vel_timeout", 0.5));
    odomFrame = declare_parameter("odom_frame", std::string("odom"));
    baseFrame = declare_parameter("base_frame", std::string("base_link"));
    // nao_localization's nao_odometry also publishes odom -> base_link: only one may.
    publishTf = declare_parameter("publish_tf", false);

    RCLCPP_INFO(get_logger(), "Loading B-Human Motion from %s (simulated: %s)", options.bhumanDir.c_str(),
                options.simulated ? "yes" : "no");
    runtime = std::make_unique<Runtime>(options);

    fallStatePub = create_publisher<nao_interfaces::msg::FallState>("motion/fall_state", 10);
    statusPub = create_publisher<nao_interfaces::msg::MotionStatus>("motion/status", 10);
    odomPub = create_publisher<nav_msgs::msg::Odometry>("motion/odom", 10);
    if(publishTf)
      tfBroadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    if(publishEffectors)
    {
      positionsPub = create_publisher<lolaCommand::JointPositions>("effectors/joint_positions", 10);
      stiffnessesPub = create_publisher<lolaCommand::JointStiffnesses>("effectors/joint_stiffnesses", 10);
      for(std::size_t i = 0; i < nao_bhuman_motion::numLolaJoints; ++i)
      {
        positionsMsg.indexes.push_back(static_cast<std::uint8_t>(i));
        stiffnessesMsg.indexes.push_back(static_cast<std::uint8_t>(i));
      }
      positionsMsg.positions.resize(nao_bhuman_motion::numLolaJoints);
      stiffnessesMsg.stiffnesses.resize(nao_bhuman_motion::numLolaJoints);
    }

    commandSub = create_subscription<nao_interfaces::msg::MotionCommand>("motion/command", 10,
      [this](const nao_interfaces::msg::MotionCommand& m) { onCommand(m); });
    cmdVelSub = create_subscription<geometry_msgs::msg::Twist>("motion/cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist& m) { onCmdVel(m); });

    // Best effort accepts both reliable and best-effort publishers.
    const auto qos = rclcpp::SensorDataQoS();
    accSub = create_subscription<lola::Accelerometer>("sensors/accelerometer", qos,
      [this](const lola::Accelerometer& m) { sensors.acc = {m.x, m.y, m.z}; haveAcc = true; });
    gyroSub = create_subscription<lola::Gyroscope>("sensors/gyroscope", qos,
      [this](const lola::Gyroscope& m) { sensors.gyro = {m.x, m.y, m.z}; });
    angleSub = create_subscription<lola::Angle>("sensors/angle", qos,
      [this](const lola::Angle& m) { sensors.angle = {m.x, m.y}; });
    fsrSub = create_subscription<lola::FSR>("sensors/fsr", qos, [this](const lola::FSR& m)
    {
      sensors.fsr = {m.l_foot_front_left, m.l_foot_front_right, m.l_foot_back_left, m.l_foot_back_right,
                     m.r_foot_front_left, m.r_foot_front_right, m.r_foot_back_left, m.r_foot_back_right};
      for(float& f : sensors.fsr)
        f = std::max(0.f, f * fsrScale);
    });
    buttonsSub = create_subscription<lola::Buttons>("sensors/buttons", qos, [this](const lola::Buttons& m)
    {
      sensors.chest = m.chest;
      sensors.lFootLeft = m.l_foot_bumper_left;
      sensors.lFootRight = m.l_foot_bumper_right;
      sensors.rFootLeft = m.r_foot_bumper_left;
      sensors.rFootRight = m.r_foot_bumper_right;
    });
    touchSub = create_subscription<lola::Touch>("sensors/touch", qos, [this](const lola::Touch& m)
    {
      sensors.headFront = m.head_front;
      sensors.headMiddle = m.head_middle;
      sensors.headRear = m.head_rear;
    });
    batterySub = create_subscription<lola::Battery>("sensors/battery", qos, [this](const lola::Battery& m)
    {
      // The message has 0..100 % (nao_lola multiplies LoLA's 0..1), B-Human wants 0..1.
      sensors.batteryCharge = std::clamp(m.charge / 100.f, 0.f, 1.f);
      sensors.batteryCurrent = m.current;
      sensors.batteryTemperature = m.temperature;
      sensors.batteryCharging = m.charging;
    });
    currentsSub = create_subscription<lola::JointCurrents>("sensors/joint_currents", qos,
      [this](const lola::JointCurrents& m) { copyJoints(m.currents, sensors.currents); });
    temperaturesSub = create_subscription<lola::JointTemperatures>("sensors/joint_temperatures", qos,
      [this](const lola::JointTemperatures& m) { copyJoints(m.temperatures, sensors.temperatures); });
    statusesSub = create_subscription<lola::JointStatuses>("sensors/joint_statuses", qos,
      [this](const lola::JointStatuses& m) { copyJoints(m.statuses, sensors.statuses); });

    // One B-Human frame per joint position message, i.e. per LoLA frame.
    positionsSub = create_subscription<lola::JointPositions>("sensors/joint_positions", qos,
      [this](const lola::JointPositions& m) { onFrame(m); });
  }

private:
  template<typename Array> static void copySigns(const std::vector<double>& values, Array& signs)
  {
    for(std::size_t i = 0; i < signs.size() && i < values.size(); ++i)
      signs[i] = values[i] < 0.0 ? -1.f : 1.f;
  }

  template<typename Source, typename Target> static void copyJoints(const Source& source, Target& target)
  {
    for(std::size_t i = 0; i < target.size() && i < source.size(); ++i)
      target[i] = static_cast<typename Target::value_type>(source[i]);
  }

  void onCommand(const nao_interfaces::msg::MotionCommand& m)
  {
    MotionCommand command;
    switch(m.motion)
    {
      case nao_interfaces::msg::MotionCommand::PLAY_DEAD: command.motion = MotionCommand::playDead; break;
      case nao_interfaces::msg::MotionCommand::STAND: command.motion = MotionCommand::stand; break;
      case nao_interfaces::msg::MotionCommand::WALK:
        command.motion = MotionCommand::walk;
        setSpeed(m.velocity, command);
        break;
      default:
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Unknown motion %u in /motion/command", m.motion);
        return;
    }
    command.standHigh = m.stand_high;
    runtime->setCommand(command);
    walkingFromCmdVel = false;
  }

  static void setSpeed(const geometry_msgs::msg::Twist& v, MotionCommand& command)
  {
    command.speedX = static_cast<float>(v.linear.x);
    command.speedY = static_cast<float>(v.linear.y);
    command.speedRotation = static_cast<float>(v.angular.z);
  }

  /** A velocity means walk, zero means stand. Also a heartbeat. */
  void onCmdVel(const geometry_msgs::msg::Twist& v)
  {
    MotionCommand command;
    setSpeed(v, command);
    const bool moving = command.speedX != 0.f || command.speedY != 0.f || command.speedRotation != 0.f;
    command.motion = moving ? MotionCommand::walk : MotionCommand::stand;
    runtime->setCommand(command);
    walkingFromCmdVel = moving;
    lastCmdVel = now();
  }

  void onFrame(const lola::JointPositions& m)
  {
    if(!haveAcc)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Waiting for /sensors/accelerometer");
      return;
    }
    copyJoints(m.positions, sensors.positions);
    const auto stamp = now();
    if(walkingFromCmdVel && stamp - lastCmdVel > cmdVelTimeout)
    {
      // cmd_vel stopped (e.g. the planner finished): stand, but do not count
      // this as a heartbeat; the behavior must keep sending commands.
      MotionCommand stand;
      stand.motion = MotionCommand::stand;
      runtime->setCommand(stand, false);
      walkingFromCmdVel = false;
    }
    runtime->step(sensors);
    if(runtime->frames() == 1)
    {
      const auto limits = runtime->walkLimits();
      RCLCPP_INFO(get_logger(), "B-Human walk limits: forward %.2f m/s, backward %.2f m/s, sideways %.2f m/s, "
                  "rotation %.2f rad/s", limits.forward, limits.backward, limits.sideways, limits.rotation);
    }
    publishOdometry(stamp);

    if(publishEffectors)
    {
      const JointCommand joints = runtime->jointCommand();
      std::copy(joints.positions.begin(), joints.positions.end(), positionsMsg.positions.begin());
      std::copy(joints.stiffnesses.begin(), joints.stiffnesses.end(), stiffnessesMsg.stiffnesses.begin());
      stiffnessesPub->publish(stiffnessesMsg);
      positionsPub->publish(positionsMsg);
    }

    const MotionStatus status = runtime->motionStatus();
    nao_interfaces::msg::MotionStatus statusMsg;
    statusMsg.header.stamp = stamp;
    statusMsg.phase = status.phase;
    statusMsg.is_motion_stable = status.isMotionStable;
    statusMsg.behavior_timed_out = status.behaviorTimedOut;
    statusPub->publish(statusMsg);
    if(status.phase != lastPhase)
      RCLCPP_INFO(get_logger(), "Motion phase: %s", MotionStatus::name(status.phase));
    if(status.behaviorTimedOut && !lastTimedOut)
      RCLCPP_ERROR(get_logger(), "No /motion/command for 4 s: B-Human makes the robot sit down");
    lastPhase = status.phase;
    lastTimedOut = status.behaviorTimedOut;

    const FallState f = runtime->fallState();
    checkAccelerometerSign(f);

    nao_interfaces::msg::FallState msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "base_link";
    msg.state = f.state;
    msg.direction = f.direction;
    msg.time_since_state_change = static_cast<float>(f.msSinceStateSwitch) / 1000.f;
    msg.ground_contact = f.groundContact;
    msg.torso_roll = f.torsoRoll;
    msg.torso_pitch = f.torsoPitch;
    fallStatePub->publish(msg);

    if(f.state != lastState || f.direction != lastDirection)
      RCLCPP_INFO(get_logger(), "Fall state: %s (%s)", FallState::name(f.state), FallState::name(f.direction));
    lastState = f.state;
    lastDirection = f.direction;
  }

  void publishOdometry(const rclcpp::Time& stamp)
  {
    const Odometry o = runtime->odometry();
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = odomFrame;
    msg.child_frame_id = baseFrame;
    msg.pose.pose.position.x = o.torsoPosition[0];
    msg.pose.pose.position.y = o.torsoPosition[1];
    msg.pose.pose.position.z = o.torsoPosition[2];
    msg.pose.pose.orientation.x = o.torsoOrientation[0];
    msg.pose.pose.orientation.y = o.torsoOrientation[1];
    msg.pose.pose.orientation.z = o.torsoOrientation[2];
    msg.pose.pose.orientation.w = o.torsoOrientation[3];
    // Walk speed of the robot's ground origin; close to the torso's while walking.
    msg.twist.twist.linear.x = o.speedX;
    msg.twist.twist.linear.y = o.speedY;
    msg.twist.twist.angular.z = o.speedRotation;
    odomPub->publish(msg);

    if(tfBroadcaster)
    {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = msg.header;
      tf.child_frame_id = baseFrame;
      tf.transform.translation.x = msg.pose.pose.position.x;
      tf.transform.translation.y = msg.pose.pose.position.y;
      tf.transform.translation.z = msg.pose.pose.position.z;
      tf.transform.rotation = msg.pose.pose.orientation;
      tfBroadcaster->sendTransform(tf);
    }
  }

  /** A wrong accelerometer sign makes a standing robot look upside down to B-Human. */
  void checkAccelerometerSign(const FallState& f)
  {
    // Only if it lasts: impacts and getting up give short readings like this too.
    if(!(f.groundContact && f.accZ < -7.f))
      upsideDownFrames = 0;
    else if(++upsideDownFrames > 83) // 1 s
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Feet on the ground but acceleration z is %.1f m/s² after correction (expected about "
                           "+9.8). Flip the parameter accelerometer_sign (LoLA and nao_webots: [-1,-1,-1]).",
                           f.accZ);
  }

  unsigned upsideDownFrames = 0;
  std::unique_ptr<Runtime> runtime;
  LolaSensors sensors;
  float fsrScale = 1.f;
  bool haveAcc = false;
  bool publishEffectors = true;
  bool publishTf = false;
  std::string odomFrame, baseFrame;
  rclcpp::Duration cmdVelTimeout{0, 0};
  rclcpp::Time lastCmdVel{0, 0, RCL_ROS_TIME};
  bool walkingFromCmdVel = false;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tfBroadcaster;
  MotionStatus::Phase lastPhase = MotionStatus::playDead;
  bool lastTimedOut = false;
  lolaCommand::JointPositions positionsMsg;
  lolaCommand::JointStiffnesses stiffnessesMsg;
  FallState::State lastState = FallState::pickedUp;
  FallState::Direction lastDirection = FallState::none;

  rclcpp::Publisher<nao_interfaces::msg::FallState>::SharedPtr fallStatePub;
  rclcpp::Publisher<nao_interfaces::msg::MotionStatus>::SharedPtr statusPub;
  rclcpp::Publisher<lolaCommand::JointPositions>::SharedPtr positionsPub;
  rclcpp::Publisher<lolaCommand::JointStiffnesses>::SharedPtr stiffnessesPub;
  rclcpp::Subscription<nao_interfaces::msg::MotionCommand>::SharedPtr commandSub;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPub;
  rclcpp::Subscription<lola::Accelerometer>::SharedPtr accSub;
  rclcpp::Subscription<lola::Gyroscope>::SharedPtr gyroSub;
  rclcpp::Subscription<lola::Angle>::SharedPtr angleSub;
  rclcpp::Subscription<lola::FSR>::SharedPtr fsrSub;
  rclcpp::Subscription<lola::Buttons>::SharedPtr buttonsSub;
  rclcpp::Subscription<lola::Touch>::SharedPtr touchSub;
  rclcpp::Subscription<lola::Battery>::SharedPtr batterySub;
  rclcpp::Subscription<lola::JointCurrents>::SharedPtr currentsSub;
  rclcpp::Subscription<lola::JointTemperatures>::SharedPtr temperaturesSub;
  rclcpp::Subscription<lola::JointStatuses>::SharedPtr statusesSub;
  rclcpp::Subscription<lola::JointPositions>::SharedPtr positionsSub;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try
  {
    rclcpp::spin(std::make_shared<BHumanMotionNode>());
  }
  catch(const std::exception& e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("bhuman_motion"), "%s", e.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
