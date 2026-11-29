
#include <functional>
#include <memory>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/transform_broadcaster.h"

class GroundTF : public rclcpp::Node {
public:
    GroundTF()
    : Node("ground_tf"),
      tf_buffer_(this->get_clock()),
      tf_listener_(tf_buffer_)
    {
        RCLCPP_INFO(get_logger(), "Ground TF Node has been started.");

        tf_broadcaster_ =
            std::make_shared<tf2_ros::TransformBroadcaster>(this);

        joint_state_sub_ =
            create_subscription<sensor_msgs::msg::JointState>(
                "/joint_states",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &GroundTF::publish_ground_tf,
                    this,
                    std::placeholders::_1
                )
            );
    }

private:

    void publish_ground_tf(
        const sensor_msgs::msg::JointState::SharedPtr msg)
    {
        try {
            geometry_msgs::msg::TransformStamped l_sole_transform;
            geometry_msgs::msg::TransformStamped r_sole_transform;

            if (msg->header.stamp.sec == 0 &&
                msg->header.stamp.nanosec == 0)
            {
                l_sole_transform = tf_buffer_.lookupTransform(
                    "base_link",
                    "l_sole",
                    tf2::TimePointZero
                );

                r_sole_transform = tf_buffer_.lookupTransform(
                    "base_link",
                    "r_sole",
                    tf2::TimePointZero
                );
            }
            else {
                rclcpp::Time stamp(msg->header.stamp);

                l_sole_transform = tf_buffer_.lookupTransform(
                    "base_link",
                    "l_sole",
                    stamp,
                    rclcpp::Duration::from_seconds(0.003)
                );

                r_sole_transform = tf_buffer_.lookupTransform(
                    "base_link",
                    "r_sole",
                    stamp,
                    rclcpp::Duration::from_seconds(0.003)
                );
            }

            min_foot_height_ = std::min(
                l_sole_transform.transform.translation.z,
                r_sole_transform.transform.translation.z
            );

            geometry_msgs::msg::TransformStamped ground_transform;

            ground_transform.header.stamp = msg->header.stamp;

            if (ground_transform.header.stamp.sec == 0 &&
                ground_transform.header.stamp.nanosec == 0)
            {
                ground_transform.header.stamp = now();
            }

            ground_transform.header.frame_id = "base_link";
            ground_transform.child_frame_id = "ground";

            ground_transform.transform.translation.x = 0.0;
            ground_transform.transform.translation.y = 0.0;
            ground_transform.transform.translation.z = min_foot_height_;

            ground_transform.transform.rotation.x = 0.0;
            ground_transform.transform.rotation.y = 0.0;
            ground_transform.transform.rotation.z = 0.0;
            ground_transform.transform.rotation.w = 1.0;

            tf_broadcaster_->sendTransform(ground_transform);

            RCLCPP_INFO_THROTTLE(
                get_logger(),
                *get_clock(),
                2000,
                "Ground TF published: %.4f",
                min_foot_height_
            );

        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                2000,
                "TF synchronization error: %s",
                ex.what()
            );
        }
    }

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

    double min_foot_height_ = 0.0;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<GroundTF>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
