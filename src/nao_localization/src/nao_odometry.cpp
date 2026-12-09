#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nao_lola_sensor_msgs/msg/fsr.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"

class NaoOdometry : public rclcpp::Node
{
public:
  NaoOdometry()
  : Node("nao_odometry"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<std::string>("left_foot_frame", "l_sole");
    declare_parameter<std::string>("right_foot_frame", "r_sole");
    declare_parameter<std::string>("fsr_topic", "/sensors/fsr");
    declare_parameter<double>("contact_threshold", 0.5);
    declare_parameter<double>("update_rate", 50.0);
    declare_parameter<double>("fsr_timeout", 0.25);
    declare_parameter<bool>("publish_tf", true);

    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    left_foot_frame_ = get_parameter("left_foot_frame").as_string();
    right_foot_frame_ = get_parameter("right_foot_frame").as_string();
    contact_threshold_ = get_parameter("contact_threshold").as_double();
    fsr_timeout_ = get_parameter("fsr_timeout").as_double();
    publish_tf_ = get_parameter("publish_tf").as_bool();

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    fsr_sub_ = create_subscription<nao_lola_sensor_msgs::msg::FSR>(
      get_parameter("fsr_topic").as_string(),
      rclcpp::SensorDataQoS(),
      std::bind(&NaoOdometry::fsr_callback, this, std::placeholders::_1));

    const double rate = std::max(1.0, get_parameter("update_rate").as_double());
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate),
      std::bind(&NaoOdometry::update, this));

    RCLCPP_INFO(
      get_logger(),
      "NAO foot-support odometry started. Frames: %s -> %s",
      odom_frame_.c_str(), base_frame_.c_str());
  }

private:
  enum class SupportFoot
  {
    NONE,
    LEFT,
    RIGHT
  };

  static double normalize_angle(double angle)
  {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  static tf2::Transform planar_transform(const tf2::Transform & transform)
  {
    tf2::Transform result;
    result.setOrigin(tf2::Vector3(
      transform.getOrigin().x(),
      transform.getOrigin().y(),
      0.0));

    tf2::Quaternion rotation;
    rotation.setRPY(0.0, 0.0, tf2::getYaw(transform.getRotation()));
    result.setRotation(rotation);
    return result;
  }

  void fsr_callback(const nao_lola_sensor_msgs::msg::FSR::SharedPtr msg)
  {
    left_fsr_ =
      msg->l_foot_front_left +
      msg->l_foot_front_right +
      msg->l_foot_back_left +
      msg->l_foot_back_right;

    right_fsr_ =
      msg->r_foot_front_left +
      msg->r_foot_front_right +
      msg->r_foot_back_left +
      msg->r_foot_back_right;

    last_fsr_time_ = now();
    has_fsr_ = true;
  }

  SupportFoot detect_support() const
  {
    const bool left_contact = left_fsr_ >= contact_threshold_;
    const bool right_contact = right_fsr_ >= contact_threshold_;

    if (support_ == SupportFoot::LEFT) {
      if (!left_contact && right_contact) {
        return SupportFoot::RIGHT;
      }
      if (left_contact) {
        return SupportFoot::LEFT;
      }
    }

    if (support_ == SupportFoot::RIGHT) {
      if (!right_contact && left_contact) {
        return SupportFoot::LEFT;
      }
      if (right_contact) {
        return SupportFoot::RIGHT;
      }
    }

    if (left_contact && right_contact) {
      return left_fsr_ >= right_fsr_ ? SupportFoot::LEFT : SupportFoot::RIGHT;
    }

    if (left_contact) {
      return SupportFoot::LEFT;
    }

    if (right_contact) {
      return SupportFoot::RIGHT;
    }

    return SupportFoot::NONE;
  }

  bool lookup_foot_transform(
    const std::string & foot_frame,
    tf2::Transform & base_to_foot)
  {
    try {
      const auto stamped = tf_buffer_.lookupTransform(
        base_frame_,
        foot_frame,
        tf2::TimePointZero);
      tf2::fromMsg(stamped.transform, base_to_foot);
      return true;
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for transform %s -> %s: %s",
        base_frame_.c_str(), foot_frame.c_str(), error.what());
      return false;
    }
  }

  void update()
  {
    if (!has_fsr_) {
      return;
    }

    if ((now() - last_fsr_time_).seconds() > fsr_timeout_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "FSR data is stale; odometry update skipped");
      return;
    }

    tf2::Transform base_to_left;
    tf2::Transform base_to_right;

    if (!lookup_foot_transform(left_foot_frame_, base_to_left) ||
        !lookup_foot_transform(right_foot_frame_, base_to_right)) {
      return;
    }

    const SupportFoot detected_support = detect_support();
    if (detected_support == SupportFoot::NONE) {
      return;
    }

    const tf2::Transform & base_to_support =
      detected_support == SupportFoot::LEFT ? base_to_left : base_to_right;

    if (!initialized_) {
      support_ = detected_support;
      world_to_support_ = base_to_support;
      world_to_base_ = tf2::Transform::getIdentity();
      initialized_ = true;
      last_pose_time_ = now();
      previous_x_ = 0.0;
      previous_y_ = 0.0;
      previous_yaw_ = 0.0;
      publish_odometry(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, now());
      return;
    }

    if (detected_support != support_) {
      world_to_support_ = world_to_base_ * base_to_support;
      support_ = detected_support;
    }

    const tf2::Transform estimated_world_to_base =
      planar_transform(world_to_support_ * base_to_support.inverse());

    const double x = estimated_world_to_base.getOrigin().x();
    const double y = estimated_world_to_base.getOrigin().y();
    const double yaw = tf2::getYaw(estimated_world_to_base.getRotation());
    const rclcpp::Time stamp = now();

    double vx = 0.0;
    double vy = 0.0;
    double wz = 0.0;
    const double dt = (stamp - last_pose_time_).seconds();

    if (dt > 0.001 && dt < 0.5) {
      const double dx = x - previous_x_;
      const double dy = y - previous_y_;
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);

      vx = (c * dx + s * dy) / dt;
      vy = (-s * dx + c * dy) / dt;
      wz = normalize_angle(yaw - previous_yaw_) / dt;
    }

    world_to_base_ = estimated_world_to_base;
    previous_x_ = x;
    previous_y_ = y;
    previous_yaw_ = yaw;
    last_pose_time_ = stamp;

    publish_odometry(x, y, yaw, vx, vy, wz, stamp);
  }

  void publish_odometry(
    double x,
    double y,
    double yaw,
    double vx,
    double vy,
    double wz,
    const rclcpp::Time & stamp)
  {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    q.normalize();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;

    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.position.z = 0.0;
    odom.pose.pose.orientation = tf2::toMsg(q);

    odom.twist.twist.linear.x = vx;
    odom.twist.twist.linear.y = vy;
    odom.twist.twist.angular.z = wz;

    odom.pose.covariance.fill(0.0);
    odom.pose.covariance[0] = 0.04;
    odom.pose.covariance[7] = 0.04;
    odom.pose.covariance[14] = 1000000.0;
    odom.pose.covariance[21] = 1000000.0;
    odom.pose.covariance[28] = 1000000.0;
    odom.pose.covariance[35] = 0.09;

    odom.twist.covariance.fill(0.0);
    odom.twist.covariance[0] = 0.10;
    odom.twist.covariance[7] = 0.10;
    odom.twist.covariance[14] = 1000000.0;
    odom.twist.covariance[21] = 1000000.0;
    odom.twist.covariance[28] = 1000000.0;
    odom.twist.covariance[35] = 0.16;

    odom_pub_->publish(odom);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = stamp;
      transform.header.frame_id = odom_frame_;
      transform.child_frame_id = base_frame_;
      transform.transform.translation.x = x;
      transform.transform.translation.y = y;
      transform.transform.translation.z = 0.0;
      transform.transform.rotation = tf2::toMsg(q);
      tf_broadcaster_->sendTransform(transform);
    }
  }

  std::string odom_frame_;
  std::string base_frame_;
  std::string left_foot_frame_;
  std::string right_foot_frame_;

  double contact_threshold_ = 3.0;
  double fsr_timeout_ = 0.25;
  double left_fsr_ = 0.0;
  double right_fsr_ = 0.0;

  bool has_fsr_ = false;
  bool initialized_ = false;
  bool publish_tf_ = true;

  SupportFoot support_ = SupportFoot::NONE;

  tf2::Transform world_to_support_;
  tf2::Transform world_to_base_;

  double previous_x_ = 0.0;
  double previous_y_ = 0.0;
  double previous_yaw_ = 0.0;

  rclcpp::Time last_fsr_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_pose_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<nao_lola_sensor_msgs::msg::FSR>::SharedPtr fsr_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NaoOdometry>());
  rclcpp::shutdown();
  return 0;
}
