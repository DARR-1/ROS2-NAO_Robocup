#include "nao_walk/walk_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nao_lola_command_msgs/msg/joint_indexes.hpp"

namespace nao_walk
{
namespace
{
using JointIndexes = nao_lola_command_msgs::msg::JointIndexes;

const std::array<uint8_t, 11> kLegIndexes = {
  JointIndexes::LHIPROLL,
  JointIndexes::LHIPPITCH,
  JointIndexes::LKNEEPITCH,
  JointIndexes::LANKLEPITCH,
  JointIndexes::LANKLEROLL,
  JointIndexes::LHIPYAWPITCH,
  JointIndexes::RHIPROLL,
  JointIndexes::RHIPPITCH,
  JointIndexes::RKNEEPITCH,
  JointIndexes::RANKLEPITCH,
  JointIndexes::RANKLEROLL
};

const std::array<uint8_t, 10> kArmIndexes = {
  JointIndexes::LSHOULDERPITCH,
  JointIndexes::LSHOULDERROLL,
  JointIndexes::LELBOWYAW,
  JointIndexes::LELBOWROLL,
  JointIndexes::LWRISTYAW,
  JointIndexes::RSHOULDERPITCH,
  JointIndexes::RSHOULDERROLL,
  JointIndexes::RELBOWYAW,
  JointIndexes::RELBOWROLL,
  JointIndexes::RWRISTYAW
};

double smoothstep(double value)
{
  const double t = std::clamp(value, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

double wrap_angle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double sanitize(double value, double limit)
{
  if (!std::isfinite(value)) {
    return 0.0;
  }
  return std::clamp(value, -limit, limit);
}
}

WalkNode::WalkNode()
: Node("walk_node"), last_command_time_(0, 0, RCL_ROS_TIME)
{
  command_timeout_ = declare_parameter<double>("command_timeout", 0.25);
  max_vx_ = declare_parameter<double>("max_vx", 0.20);
  max_vy_ = declare_parameter<double>("max_vy", 0.10);
  max_vtheta_ = declare_parameter<double>("max_vtheta", 0.60);
  control_period_ = declare_parameter<double>("control_period", 0.012);
  blend_time_ = declare_parameter<double>("blend_time", 1.5);
  pitch_target_ = declare_parameter<double>("pitch_target", 0.175);
  auto_pitch_offset_ = declare_parameter<bool>("auto_pitch_offset", true);
  pitch_offset_ = static_cast<float>(declare_parameter<double>("pitch_offset", 0.0));
  base_height_ = declare_parameter<double>("base_height", 0.0);
  publish_tf_ = declare_parameter<bool>("publish_tf", true);
  odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
  base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
  const std::string command_topic =
    declare_parameter<std::string>("cmd_vel_topic", "/walk/cmd_vel");
  const double odom_rate = declare_parameter<double>("odom_rate", 50.0);

  adapter_ = std::make_unique<HTWKAdapter>(control_period_);
  adapter_->reset();
  adapter_->set_pitch_offset(pitch_offset_);

  const auto latched = rclcpp::QoS(1).reliable().transient_local();

  command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
    command_topic, 10,
    std::bind(&WalkNode::command_callback, this, std::placeholders::_1));

  enable_subscription_ = create_subscription<std_msgs::msg::Bool>(
    "/walk/enable", latched,
    std::bind(&WalkNode::enable_callback, this, std::placeholders::_1));

  fsr_subscription_ = create_subscription<nao_lola_sensor_msgs::msg::FSR>(
    "/sensors/fsr", rclcpp::SensorDataQoS(),
    std::bind(&WalkNode::fsr_callback, this, std::placeholders::_1));

  angle_subscription_ = create_subscription<nao_lola_sensor_msgs::msg::Angle>(
    "/sensors/angle", rclcpp::SensorDataQoS(),
    std::bind(&WalkNode::angle_callback, this, std::placeholders::_1));

  gyroscope_subscription_ = create_subscription<nao_lola_sensor_msgs::msg::Gyroscope>(
    "/sensors/gyroscope", rclcpp::SensorDataQoS(),
    std::bind(&WalkNode::gyroscope_callback, this, std::placeholders::_1));

  joint_positions_subscription_ =
    create_subscription<nao_lola_sensor_msgs::msg::JointPositions>(
    "/sensors/joint_positions", rclcpp::SensorDataQoS(),
    std::bind(&WalkNode::joint_positions_callback, this, std::placeholders::_1));

  position_publisher_ = create_publisher<nao_lola_command_msgs::msg::JointPositions>(
    "/effectors/joint_positions", 10);

  stiffness_publisher_ = create_publisher<nao_lola_command_msgs::msg::JointStiffnesses>(
    "/effectors/joint_stiffnesses", 10);

  odometry_publisher_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

  active_publisher_ = create_publisher<std_msgs::msg::Bool>("/walk/active", latched);

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  odometry_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / std::max(odom_rate, 1.0)),
    std::bind(&WalkNode::publish_odometry, this));

  publish_active(false);

  RCLCPP_INFO(
    get_logger(),
    "WalkNode listo: cmd_vel=%s control_period=%.4f max_vx=%.2f max_vy=%.2f max_vtheta=%.2f",
    command_topic.c_str(), control_period_, max_vx_, max_vy_, max_vtheta_);
}

void WalkNode::command_callback(const geometry_msgs::msg::Twist::SharedPtr message)
{
  command_.vx = sanitize(message->linear.x, max_vx_);
  command_.vy = sanitize(message->linear.y, max_vy_);
  command_.vtheta = sanitize(message->angular.z, max_vtheta_);
  last_command_time_ = now();
}

void WalkNode::enable_callback(const std_msgs::msg::Bool::SharedPtr message)
{
  if (message->data) {
    start_walking();
  } else {
    request_stop();
  }
}

void WalkNode::fsr_callback(const nao_lola_sensor_msgs::msg::FSR::SharedPtr message)
{
  sensors_.fsr = {
    message->l_foot_front_left,
    message->l_foot_front_right,
    message->l_foot_back_left,
    message->l_foot_back_right,
    message->r_foot_front_left,
    message->r_foot_front_right,
    message->r_foot_back_left,
    message->r_foot_back_right
  };
  have_fsr_ = true;
}

void WalkNode::angle_callback(const nao_lola_sensor_msgs::msg::Angle::SharedPtr message)
{
  sensors_.roll = message->x;
  sensors_.pitch = message->y;
  have_angle_ = true;
}

void WalkNode::gyroscope_callback(const nao_lola_sensor_msgs::msg::Gyroscope::SharedPtr message)
{
  sensors_.gyro_x = message->x;
  sensors_.gyro_y = message->y;
  sensors_.gyro_z = message->z;
  have_gyroscope_ = true;
}

void WalkNode::joint_positions_callback(
  const nao_lola_sensor_msgs::msg::JointPositions::SharedPtr message)
{
  for (size_t i = 0; i < kNumJoints; ++i) {
    joint_positions_[i] = message->positions[i];
  }
  have_positions_ = true;

  if (start_requested_ && mode_ == Mode::IDLE) {
    start_walking();
  }

  step();
}

void WalkNode::set_mode(Mode mode)
{
  mode_ = mode;
}

void WalkNode::start_walking()
{
  if (mode_ == Mode::STOPPING) {
    stop_settled_ = 0.0;
    set_mode(Mode::WALKING);
    return;
  }

  if (mode_ != Mode::IDLE) {
    return;
  }

  if (!have_positions_ || !have_fsr_ || !have_angle_ || !have_gyroscope_) {
    start_requested_ = true;
    return;
  }

  start_requested_ = false;

  start_positions_ = joint_positions_;
  adapter_->reset();
  adapter_->set_pitch_offset(pitch_offset_);
  command_ = WalkCommand{};
  blend_elapsed_ = 0.0;
  stop_settled_ = 0.0;
  pitch_sum_ = 0.0;
  pitch_samples_ = 0;
  last_leg_stiffness_ = -1.0f;
  last_arm_stiffness_ = -1.0f;

  set_mode(Mode::BLENDING);

  RCLCPP_INFO(get_logger(), "Caminata habilitada, transicion a la postura de caminata");
}

void WalkNode::request_stop()
{
  start_requested_ = false;

  if (mode_ == Mode::BLENDING) {
    set_mode(Mode::IDLE);
    publish_active(false);
    return;
  }

  if (mode_ == Mode::WALKING) {
    set_mode(Mode::STOPPING);
    stop_settled_ = 0.0;
  }
}

void WalkNode::finish_blending()
{
  if (auto_pitch_offset_ && pitch_samples_ > 0) {
    const double mean = pitch_sum_ / static_cast<double>(pitch_samples_);
    pitch_offset_ = static_cast<float>(std::clamp(pitch_target_ - mean, -0.5, 0.5));
    adapter_->set_pitch_offset(pitch_offset_);
    RCLCPP_INFO(
      get_logger(), "Pitch en reposo %.3f rad, offset aplicado %.3f rad", mean, pitch_offset_);
  }

  set_mode(Mode::WALKING);
  publish_active(true);
}

void WalkNode::step()
{
  if (mode_ == Mode::IDLE || !have_fsr_ || !have_angle_ || !have_gyroscope_) {
    return;
  }

  WalkCommand command;

  if (mode_ == Mode::WALKING &&
    (now() - last_command_time_).seconds() <= command_timeout_)
  {
    command = command_;
  }

  adapter_->set_command(command);

  const WalkFrame frame = adapter_->step(sensors_);

  double alpha = 1.0;

  if (mode_ == Mode::BLENDING) {
    blend_elapsed_ += control_period_;
    alpha = smoothstep(blend_elapsed_ / std::max(blend_time_, 0.05));

    if (blend_elapsed_ >= blend_time_ - 0.5) {
      pitch_sum_ += sensors_.pitch;
      ++pitch_samples_;
    }
  }

  publish_stiffness(frame, mode_ == Mode::BLENDING && blend_elapsed_ <= control_period_ * 1.5);
  publish_joints(frame, alpha);
  integrate_odometry(frame.movement);

  if (mode_ == Mode::BLENDING && blend_elapsed_ >= blend_time_) {
    finish_blending();
  } else if (mode_ == Mode::STOPPING) {
    if (frame.standing) {
      stop_settled_ += control_period_;
    } else {
      stop_settled_ = 0.0;
    }

    if (stop_settled_ >= 0.3) {
      set_mode(Mode::IDLE);
      publish_active(false);
      RCLCPP_INFO(get_logger(), "Caminata detenida");
    }
  }
}

void WalkNode::integrate_odometry(const WalkMovement & movement)
{
  const double mid_yaw = odom_yaw_ + 0.5 * movement.theta;
  const double c = std::cos(mid_yaw);
  const double s = std::sin(mid_yaw);

  odom_x_ += movement.x * c - movement.y * s;
  odom_y_ += movement.x * s + movement.y * c;
  odom_yaw_ = wrap_angle(odom_yaw_ + movement.theta);

  const double alpha = 0.1;
  odom_vx_ += alpha * (movement.x / control_period_ - odom_vx_);
  odom_vy_ += alpha * (movement.y / control_period_ - odom_vy_);
  odom_vtheta_ += alpha * (movement.theta / control_period_ - odom_vtheta_);
}

void WalkNode::publish_joints(const WalkFrame & frame, double alpha)
{
  nao_lola_command_msgs::msg::JointPositions message;

  message.indexes.reserve(kLegIndexes.size() + kArmIndexes.size());
  message.positions.reserve(kLegIndexes.size() + kArmIndexes.size());

  auto append = [&](uint8_t index, float target) {
      const float start = start_positions_[index];
      message.indexes.push_back(index);
      message.positions.push_back(
        static_cast<float>(start + alpha * (static_cast<double>(target) - start)));
    };

  for (size_t i = 0; i < kLegIndexes.size(); ++i) {
    append(kLegIndexes[i], frame.legs[i]);
  }

  for (size_t i = 0; i < kArmIndexes.size(); ++i) {
    append(kArmIndexes[i], frame.arms[i]);
  }

  position_publisher_->publish(message);
}

void WalkNode::publish_stiffness(const WalkFrame & frame, bool force)
{
  const float legs = std::clamp(frame.leg_stiffness, 0.0f, 1.0f);
  const float arms = std::clamp(frame.arm_stiffness, 0.0f, 1.0f);

  if (!force &&
    std::fabs(legs - last_leg_stiffness_) < 0.01f &&
    std::fabs(arms - last_arm_stiffness_) < 0.01f)
  {
    return;
  }

  nao_lola_command_msgs::msg::JointStiffnesses message;

  for (const auto index : kLegIndexes) {
    message.indexes.push_back(index);
    message.stiffnesses.push_back(legs);
  }

  for (const auto index : kArmIndexes) {
    message.indexes.push_back(index);
    message.stiffnesses.push_back(arms);
  }

  stiffness_publisher_->publish(message);

  last_leg_stiffness_ = legs;
  last_arm_stiffness_ = arms;
}

void WalkNode::publish_odometry()
{
  const auto stamp = now();

  const double qz = std::sin(odom_yaw_ * 0.5);
  const double qw = std::cos(odom_yaw_ * 0.5);

  if (publish_tf_) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = odom_frame_;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = odom_x_;
    transform.transform.translation.y = odom_y_;
    transform.transform.translation.z = base_height_;
    transform.transform.rotation.x = 0.0;
    transform.transform.rotation.y = 0.0;
    transform.transform.rotation.z = qz;
    transform.transform.rotation.w = qw;
    tf_broadcaster_->sendTransform(transform);
  }

  nav_msgs::msg::Odometry odometry;
  odometry.header.stamp = stamp;
  odometry.header.frame_id = odom_frame_;
  odometry.child_frame_id = base_frame_;
  odometry.pose.pose.position.x = odom_x_;
  odometry.pose.pose.position.y = odom_y_;
  odometry.pose.pose.position.z = base_height_;
  odometry.pose.pose.orientation.z = qz;
  odometry.pose.pose.orientation.w = qw;
  odometry.twist.twist.linear.x = odom_vx_;
  odometry.twist.twist.linear.y = odom_vy_;
  odometry.twist.twist.angular.z = odom_vtheta_;

  odometry.pose.covariance[0] = 0.02;
  odometry.pose.covariance[7] = 0.02;
  odometry.pose.covariance[14] = 1.0e6;
  odometry.pose.covariance[21] = 1.0e6;
  odometry.pose.covariance[28] = 1.0e6;
  odometry.pose.covariance[35] = 0.05;
  odometry.twist.covariance[0] = 0.02;
  odometry.twist.covariance[7] = 0.02;
  odometry.twist.covariance[14] = 1.0e6;
  odometry.twist.covariance[21] = 1.0e6;
  odometry.twist.covariance[28] = 1.0e6;
  odometry.twist.covariance[35] = 0.05;

  odometry_publisher_->publish(odometry);
}

void WalkNode::publish_active(bool active)
{
  std_msgs::msg::Bool message;
  message.data = active;
  active_publisher_->publish(message);
}
}
