
#pragma once

#include <cmath>
#include <string>

#include <nlohmann/json.hpp>

#include "nao_action_module/action_module.hpp"
#include "nao_action_module/state_macros.hpp"

#include "nao_lola_command_msgs/msg/joint_positions.hpp"
#include "nao_lola_command_msgs/msg/joint_stiffnesses.hpp"
#include "nao_lola_command_msgs/msg/joint_indexes.hpp"
#include "nao_lola_sensor_msgs/msg/joint_positions.hpp"
#include "nao_lola_sensor_msgs/msg/joint_indexes.hpp"

class LookTo : public ActionModule
{
public:
    using Self = LookTo;

    using JointPositions =
        nao_lola_command_msgs::msg::JointPositions;

    using JointStiffnesses =
        nao_lola_command_msgs::msg::JointStiffnesses;

    using SensorPositions =
        nao_lola_sensor_msgs::msg::JointPositions;

    double desired_yaw = 0.0;
    double desired_pitch = 0.0;
    double stiffness = 0.0;

    double actual_yaw = 0.0;
    double actual_pitch = 0.0;

    double tolerance = 0.03;

    bool received_positions = false;

    rclcpp::Publisher<JointPositions>::SharedPtr position_pub;
    rclcpp::Publisher<JointStiffnesses>::SharedPtr stiffness_pub;
    rclcpp::Subscription<SensorPositions>::SharedPtr position_sub;

    LookTo(
        rclcpp::Node *node,
        const std::string &parameters)
        : ActionModule(node)
    {
        parse_parameters(parameters);

        position_pub = node->create_publisher<JointPositions>(
            "/effectors/joint_positions", 10
        );

        stiffness_pub = node->create_publisher<JointStiffnesses>(
            "/effectors/joint_stiffnesses", 10
        );

        position_sub = node->create_subscription<SensorPositions>(
            "/sensors/joint_positions",
            10,
            [this](const SensorPositions::SharedPtr msg) {

                actual_yaw = msg->positions[
                    nao_lola_sensor_msgs::msg::JointIndexes::HEADYAW
                ];

                actual_pitch = msg->positions[
                    nao_lola_sensor_msgs::msg::JointIndexes::HEADPITCH
                ];

                received_positions = true;
            }
        );

        RCLCPP_INFO(
            node->get_logger(),
            "LookTo iniciado: yaw=%.3f pitch=%.3f stiffness=%.2f tolerance=%.3f",
            desired_yaw,
            desired_pitch,
            stiffness,
            tolerance
        );
    }

private:

    void parse_parameters(const std::string &parameters)
    {
        if (parameters.empty())
            return;

        try
        {
            const auto json = nlohmann::json::parse(parameters);

            if (!json.is_object())
            {
                RCLCPP_ERROR(
                    node_->get_logger(),
                    "LookTo: los parametros deben ser un objeto JSON"
                );
                return;
            }

            auto read_number = [&](const std::string &key, double &value) {

                if (!json.contains(key))
                    return;

                if (!json[key].is_number())
                {
                    RCLCPP_WARN(
                        node_->get_logger(),
                        "LookTo: parametro '%s' debe ser numerico",
                        key.c_str()
                    );
                    return;
                }

                const double candidate = json[key].get<double>();

                if (!std::isfinite(candidate))
                {
                    RCLCPP_WARN(
                        node_->get_logger(),
                        "LookTo: parametro '%s' no es finito",
                        key.c_str()
                    );
                    return;
                }

                value = candidate;
            };

            read_number("yaw", desired_yaw);
            read_number("pitch", desired_pitch);
            read_number("stiffness", stiffness);
            read_number("tolerance", tolerance);

            if (stiffness < 0.0 || stiffness > 1.0)
            {
                RCLCPP_WARN(
                    node_->get_logger(),
                    "LookTo: stiffness fuera de rango [0,1], usando 0.0"
                );
                stiffness = 0.0;
            }

            if (tolerance <= 0.0)
            {
                RCLCPP_WARN(
                    node_->get_logger(),
                    "LookTo: tolerance debe ser positiva, usando 0.03"
                );
                tolerance = 0.03;
            }
        }
        catch (const nlohmann::json::exception &e)
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "LookTo: error interpretando parametros JSON: %s",
                e.what()
            );
        }
    }

public:

    void set_target(double yaw, double pitch)
    {
        desired_yaw = yaw;
        desired_pitch = pitch;
    }

    void set_stiffness(double value)
    {
        stiffness = value;
    }

    void publish_stiffness()
    {
        JointStiffnesses msg;

        msg.indexes = {
            nao_lola_command_msgs::msg::JointIndexes::HEADYAW,
            nao_lola_command_msgs::msg::JointIndexes::HEADPITCH
        };

        msg.stiffnesses = {
            static_cast<float>(stiffness),
            static_cast<float>(stiffness)
        };

        stiffness_pub->publish(msg);
    }

    void publish_position()
    {
        JointPositions msg;

        msg.indexes = {
            nao_lola_command_msgs::msg::JointIndexes::HEADYAW,
            nao_lola_command_msgs::msg::JointIndexes::HEADPITCH
        };

        msg.positions = {
            static_cast<float>(desired_yaw),
            static_cast<float>(desired_pitch)
        };

        position_pub->publish(msg);
    }

    bool reached()
    {
        if (!received_positions)
            return false;

        return
            std::abs(actual_yaw - desired_yaw) < tolerance &&
            std::abs(actual_pitch - desired_pitch) < tolerance;
    }

    initial_state(publish_topics)

        action {
            self.publish_stiffness();
            self.publish_position();
        }

        transition {
            if (self.reached())
                goto(done);

            stay;
        }

    end_state(publish_topics)

    state(done)

        action {
            self.finish();
        }

        transition {
            stay;
        }

    end_state(done)
};

#include "nao_action_module/state_macros_off.hpp"
