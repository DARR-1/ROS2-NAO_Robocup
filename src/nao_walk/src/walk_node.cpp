#include "nao_walk/walk_node.hpp"
#include <algorithm>
#include <cmath>

namespace nao_walk
{
WalkNode::WalkNode()
: Node("walk_node"), last_command_time_(now())
{
  command_timeout_ = declare_parameter<double>("command_timeout", 0.25);
  max_vx_ = declare_parameter<double>("max_vx", 0.10);
  max_vy_ = declare_parameter<double>("max_vy", 0.05);
  max_vtheta_ = declare_parameter<double>("max_vtheta", 0.20);

  command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
    "/walk/cmd_vel", 10,
    std::bind(&WalkNode::command_callback, this, std::placeholders::_1));

  update_timer_ = create_wall_timer(
    std::chrono::milliseconds(12),
    std::bind(&WalkNode::update_callback, this));

  RCLCPP_WARN(get_logger(), "WalkNode is running in command-validation mode; no actuator output is connected.");
}

void WalkNode::command_callback(const geometry_msgs::msg::Twist::SharedPtr message)
{
  WalkCommand command;
  command.vx = std::clamp(message->linear.x, -max_vx_, max_vx_);
  command.vy = std::clamp(message->linear.y, -max_vy_, max_vy_);
  command.vtheta = std::clamp(message->angular.z, -max_vtheta_, max_vtheta_);
  adapter_.set_command(command);
  last_command_time_ = now();
}

void WalkNode::update_callback()
{
  if ((now() - last_command_time_).seconds() > command_timeout_) {
    adapter_.stop();
  }
  const auto command = adapter_.command();
  RCLCPP_DEBUG(get_logger(), "Validated command vx=%.3f vy=%.3f vtheta=%.3f", command.vx, command.vy, command.vtheta);
}
}
