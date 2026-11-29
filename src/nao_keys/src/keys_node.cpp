#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nao_lola_sensor_msgs/msg/buttons.hpp"
#include "nao_lola_sensor_msgs/msg/touch.hpp"
#include "nao_keys/button_tracker.hpp"

using nao_lola_sensor_msgs::msg::Buttons;
using nao_lola_sensor_msgs::msg::Touch;

class KeysNode : public rclcpp::Node
{
public:
  KeysNode()
  : Node("keys_node")
  {
    const double timeout = declare_parameter("multi_press_timeout", 0.5);
    const double rate = declare_parameter("publish_rate", 50.0);

    head_front_  = std::make_unique<nao_keys::ButtonTracker>(this, "head_front", timeout);
    head_middle_ = std::make_unique<nao_keys::ButtonTracker>(this, "head_middle", timeout);
    head_rear_   = std::make_unique<nao_keys::ButtonTracker>(this, "head_rear", timeout);
    chest_       = std::make_unique<nao_keys::ButtonTracker>(this, "chest", timeout);
    left_foot_   = std::make_unique<nao_keys::ButtonTracker>(this, "left_foot", timeout);
    right_foot_  = std::make_unique<nao_keys::ButtonTracker>(this, "right_foot", timeout);

    buttons_sub_ = create_subscription<Buttons>(
      "sensors/buttons", rclcpp::SensorDataQoS(),
      [this](const Buttons::SharedPtr msg) {buttons_ = *msg;});

    touch_sub_ = create_subscription<Touch>(
      "sensors/touch", rclcpp::SensorDataQoS(),
      [this](const Touch::SharedPtr msg) {touch_ = *msg;});

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this]() {tick();});
  }

private:
  void tick()
  {
    head_front_->update(touch_.head_front);
    head_middle_->update(touch_.head_middle);
    head_rear_->update(touch_.head_rear);
    chest_->update(buttons_.chest);
    left_foot_->update(buttons_.l_foot_bumper_left || buttons_.l_foot_bumper_right);
    right_foot_->update(buttons_.r_foot_bumper_left || buttons_.r_foot_bumper_right);
  }

  Buttons buttons_;
  Touch touch_;
  rclcpp::Subscription<Buttons>::SharedPtr buttons_sub_;
  rclcpp::Subscription<Touch>::SharedPtr touch_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::unique_ptr<nao_keys::ButtonTracker> head_front_, head_middle_, head_rear_,
    chest_, left_foot_, right_foot_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<KeysNode>());
  rclcpp::shutdown();
  return 0;
}