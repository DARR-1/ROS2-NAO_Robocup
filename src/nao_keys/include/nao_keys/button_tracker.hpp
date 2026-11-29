#pragma once

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"

namespace nao_keys
{

/**
 * Lleva el estado de UN boton y publica:
 *   keys/<name>/count    (std_msgs/Int32)   pulsaciones seguidas
 *   keys/<name>/duration (std_msgs/Float32) segundos que lleva presionado
 *
 * - "Seguidas": cada nueva pulsacion cuenta si ocurre antes de
 *   `multi_press_timeout` segundos desde que soltaste la anterior.
 *   Si pasa ese tiempo sin pulsar, count vuelve a 0.
 * - duration vale 0.0 cuando el boton no esta presionado.
 */
class ButtonTracker
{
public:
  ButtonTracker(
    rclcpp::Node * node, const std::string & name, double multi_press_timeout)
  : node_(node), timeout_(multi_press_timeout)
  {
    count_pub_ = node->create_publisher<std_msgs::msg::Int32>(
      "keys/" + name + "/count", 10);
    duration_pub_ = node->create_publisher<std_msgs::msg::Float32>(
      "keys/" + name + "/duration", 10);
    press_start_ = last_release_ = node->now();
  }

  void update(bool pressed)
  {
    const auto now = node_->now();

    if (pressed && !was_pressed_) {            // flanco de subida
      if (count_ > 0 && (now - last_release_).seconds() <= timeout_) {
        count_++;
      } else {
        count_ = 1;
      }
      press_start_ = now;
    } else if (!pressed && was_pressed_) {     // flanco de bajada
      last_release_ = now;
    }

    // Se acabo la ventana de tiempo: reiniciar contador
    if (!pressed && count_ > 0 && (now - last_release_).seconds() > timeout_) {
      count_ = 0;
    }

    was_pressed_ = pressed;

    std_msgs::msg::Int32 count_msg;
    count_msg.data = count_;
    count_pub_->publish(count_msg);

    std_msgs::msg::Float32 dur_msg;
    dur_msg.data = pressed ? static_cast<float>((now - press_start_).seconds()) : 0.0f;
    duration_pub_->publish(dur_msg);
  }

private:
  rclcpp::Node * node_;
  double timeout_;
  bool was_pressed_{false};
  int count_{0};
  rclcpp::Time press_start_;
  rclcpp::Time last_release_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr count_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr duration_pub_;
};

}  // namespace nao_keys