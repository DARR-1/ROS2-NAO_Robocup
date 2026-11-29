
#pragma once

#include <string>
#include <unordered_map>

#include <rclcpp/rclcpp.hpp>
#include "nao_lola_sensor_msgs/msg/joint_positions.hpp"

class ActionModule;

class State
{
public:
  State(ActionModule & module, const std::string & name, bool initial);
  State(const State &) = delete;
  State & operator=(const State &) = delete;
  virtual ~State() = default;

  const std::string name;

  virtual void action() = 0;
  virtual std::string transition();
};

class ActionModule
{
public:
  ActionModule(rclcpp::Node * node, bool run_loop = false);
  virtual ~ActionModule();

  virtual bool is_finished() { return finished_; }

  void add_state(State * state);
  void add_initial_state(State * state);
  void update();

protected:
  void finish() { finished_ = true; }

  bool finished_ = false;
  rclcpp::Node * node_;

  double dt_ = 0.004; // 4 ms

private:
  bool run_loop_;

  std::unordered_map<std::string, State *> states_;
  std::string actual_state_;

  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Subscription<
      nao_lola_sensor_msgs::msg::JointPositions>::SharedPtr update_sub_;

  std::chrono::steady_clock::time_point last_update_;
  bool have_last_update_ = false;
};
