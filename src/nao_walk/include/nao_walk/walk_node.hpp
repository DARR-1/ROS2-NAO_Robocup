#pragma once

#include <chrono>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nao_walk/htwk_adapter.hpp"

namespace nao_walk
{
class WalkNode : public rclcpp::Node
{
public:
  WalkNode();

private:
  void command_callback(const geometry_msgs::msg::Twist::SharedPtr message);
  void update_callback();

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::TimerBase::SharedPtr update_timer_;
  HTWKAdapter adapter_;
  rclcpp::Time last_command_time_;
  double command_timeout_;
  double max_vx_;
  double max_vy_;
  double max_vtheta_;
};
}
