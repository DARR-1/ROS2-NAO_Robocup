#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "nao_lola_command_msgs/msg/joint_positions.hpp"
#include "nao_lola_command_msgs/msg/joint_stiffnesses.hpp"
#include "nao_lola_sensor_msgs/msg/angle.hpp"
#include "nao_lola_sensor_msgs/msg/fsr.hpp"
#include "nao_lola_sensor_msgs/msg/gyroscope.hpp"
#include "nao_lola_sensor_msgs/msg/joint_positions.hpp"

#include "nao_walk/htwk_adapter.hpp"

namespace nao_walk
{
class WalkNode : public rclcpp::Node
{
public:
  WalkNode();

private:
  enum class Mode { IDLE, BLENDING, WALKING, STOPPING };

  static constexpr size_t kNumJoints = 25;

  void command_callback(const geometry_msgs::msg::Twist::SharedPtr message);
  void enable_callback(const std_msgs::msg::Bool::SharedPtr message);
  void fsr_callback(const nao_lola_sensor_msgs::msg::FSR::SharedPtr message);
  void angle_callback(const nao_lola_sensor_msgs::msg::Angle::SharedPtr message);
  void gyroscope_callback(const nao_lola_sensor_msgs::msg::Gyroscope::SharedPtr message);
  void joint_positions_callback(const nao_lola_sensor_msgs::msg::JointPositions::SharedPtr message);

  void start_walking();
  void request_stop();
  void finish_blending();
  void step();
  void integrate_odometry(const WalkMovement & movement);
  void publish_joints(const WalkFrame & frame, double alpha);
  void publish_stiffness(const WalkFrame & frame, bool force);
  void publish_odometry();
  void publish_active(bool active);
  void set_mode(Mode mode);

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_subscription_;
  rclcpp::Subscription<nao_lola_sensor_msgs::msg::FSR>::SharedPtr fsr_subscription_;
  rclcpp::Subscription<nao_lola_sensor_msgs::msg::Angle>::SharedPtr angle_subscription_;
  rclcpp::Subscription<nao_lola_sensor_msgs::msg::Gyroscope>::SharedPtr gyroscope_subscription_;
  rclcpp::Subscription<nao_lola_sensor_msgs::msg::JointPositions>::SharedPtr
    joint_positions_subscription_;

  rclcpp::Publisher<nao_lola_command_msgs::msg::JointPositions>::SharedPtr position_publisher_;
  rclcpp::Publisher<nao_lola_command_msgs::msg::JointStiffnesses>::SharedPtr stiffness_publisher_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_publisher_;
  rclcpp::TimerBase::SharedPtr odometry_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::unique_ptr<HTWKAdapter> adapter_;

  Mode mode_{Mode::IDLE};

  WalkCommand command_;
  rclcpp::Time last_command_time_;

  WalkSensors sensors_;
  std::array<float, kNumJoints> joint_positions_{};
  std::array<float, kNumJoints> start_positions_{};
  bool have_fsr_{false};
  bool have_angle_{false};
  bool have_gyroscope_{false};
  bool have_positions_{false};
  bool start_requested_{false};

  double blend_elapsed_{0.0};
  double stop_settled_{0.0};
  double pitch_sum_{0.0};
  int pitch_samples_{0};
  float pitch_offset_{0.0f};
  float last_leg_stiffness_{-1.0f};
  float last_arm_stiffness_{-1.0f};

  double odom_x_{0.0};
  double odom_y_{0.0};
  double odom_yaw_{0.0};
  double odom_vx_{0.0};
  double odom_vy_{0.0};
  double odom_vtheta_{0.0};

  double command_timeout_;
  double max_vx_;
  double max_vy_;
  double max_vtheta_;
  double control_period_;
  double blend_time_;
  double pitch_target_;
  bool auto_pitch_offset_;
  double base_height_;
  bool publish_tf_;
  std::string odom_frame_;
  std::string base_frame_;
};
}
