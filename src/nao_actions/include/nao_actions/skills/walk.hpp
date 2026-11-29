#pragma once

#include <algorithm>
#include <cmath>
#include <string>

#include <nlohmann/json.hpp>

#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"

#include "nao_action_module/action_module.hpp"
#include "nao_action_module/state_macros.hpp"

class Walk : public ActionModule
{
public:
    using Self = Walk;

    using Twist = geometry_msgs::msg::Twist;
    using Bool = std_msgs::msg::Bool;

    static constexpr double START_TIMEOUT = 8.0;
    static constexpr double STOP_TIMEOUT = 6.0;
    static constexpr double DEFAULT_DURATION = 3.0;

    double vx = 0.0;
    double vy = 0.0;
    double vtheta = 0.0;
    double duration = DEFAULT_DURATION;

    double elapsed = 0.0;
    double wait_elapsed = 0.0;

    bool follow_cmd_vel = false;
    bool parameters_valid = false;
    bool walk_active = false;
    bool enable_sent = false;
    bool stop_sent = false;

    rclcpp::Publisher<Twist>::SharedPtr command_pub;
    rclcpp::Publisher<Bool>::SharedPtr enable_pub;
    rclcpp::Subscription<Bool>::SharedPtr active_sub;

    explicit Walk(
        rclcpp::Node *node,
        const std::string &parameters)
        : ActionModule(node)
    {
        parse_parameters(parameters);

        const auto latched = rclcpp::QoS(1).reliable().transient_local();

        command_pub = node->create_publisher<Twist>(
            "/walk/cmd_vel", 10
        );

        enable_pub = node->create_publisher<Bool>(
            "/walk/enable", latched
        );

        active_sub = node->create_subscription<Bool>(
            "/walk/active",
            latched,
            [this](const Bool::SharedPtr msg)
            {
                walk_active = msg->data;
            }
        );
    }

    ~Walk() override
    {
        if (!parameters_valid || stop_sent || !enable_sent)
            return;

        publish_command(0.0, 0.0, 0.0);
        publish_enable(false);
    }

private:
    void publish_command(double x, double y, double theta)
    {
        Twist msg;

        msg.linear.x = x;
        msg.linear.y = y;
        msg.angular.z = theta;

        command_pub->publish(msg);
    }

    void publish_enable(bool enable)
    {
        Bool msg;

        msg.data = enable;

        enable_pub->publish(msg);
    }

    void parse_parameters(const std::string &parameters)
    {
        if (parameters.empty())
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Walk: parametros vacios"
            );
            return;
        }

        try
        {
            const auto json = nlohmann::json::parse(parameters);

            if (!json.is_object())
            {
                RCLCPP_ERROR(
                    node_->get_logger(),
                    "Walk: los parametros deben ser un objeto JSON"
                );
                return;
            }

            if (json.contains("mode"))
            {
                if (!json["mode"].is_string())
                {
                    RCLCPP_ERROR(
                        node_->get_logger(),
                        "Walk: 'mode' debe ser texto"
                    );
                    return;
                }

                const std::string mode = json["mode"].get<std::string>();

                if (mode == "cmd_vel")
                {
                    follow_cmd_vel = true;
                    parameters_valid = true;

                    RCLCPP_INFO(
                        node_->get_logger(),
                        "Walk: modo cmd_vel, siguiendo /walk/cmd_vel hasta cancelar"
                    );
                    return;
                }

                if (mode != "velocity")
                {
                    RCLCPP_ERROR(
                        node_->get_logger(),
                        "Walk: modo desconocido '%s'",
                        mode.c_str()
                    );
                    return;
                }
            }

            auto read_number = [&](const std::string &key, double &value) {

                if (!json.contains(key))
                {
                    RCLCPP_ERROR(
                        node_->get_logger(),
                        "Walk: falta el parametro '%s'",
                        key.c_str()
                    );
                    return false;
                }

                if (!json[key].is_number())
                {
                    RCLCPP_ERROR(
                        node_->get_logger(),
                        "Walk: parametro '%s' debe ser numerico",
                        key.c_str()
                    );
                    return false;
                }

                const double candidate = json[key].get<double>();

                if (!std::isfinite(candidate))
                {
                    RCLCPP_ERROR(
                        node_->get_logger(),
                        "Walk: parametro '%s' no es finito",
                        key.c_str()
                    );
                    return false;
                }

                value = candidate;
                return true;
            };

            const bool valid_x = read_number("vx", vx);
            const bool valid_y = read_number("vy", vy);
            const bool valid_theta = read_number("vtheta", vtheta);

            if (!(valid_x && valid_y && valid_theta))
                return;

            if (json.contains("duration"))
            {
                if (!read_number("duration", duration) || duration < 0.0)
                {
                    RCLCPP_ERROR(
                        node_->get_logger(),
                        "Walk: 'duration' debe ser un numero mayor o igual a 0"
                    );
                    return;
                }
            }

            parameters_valid = true;

            RCLCPP_INFO(
                node_->get_logger(),
                "Walk: solicitud validada vx=%.3f vy=%.3f vtheta=%.3f duration=%.2f",
                vx,
                vy,
                vtheta,
                duration
            );
        }
        catch (const nlohmann::json::exception &e)
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Walk: error interpretando parametros JSON: %s",
                e.what()
            );
        }
    }

public:

    initial_state(validate)

        action
        {
            if (!self.parameters_valid)
                self.finish();
        }

        transition
        {
            if (!self.parameters_valid)
                goto(finished);

            goto(starting);
        }

    end_state(validate)

    state(starting)

        action
        {
            if (!self.enable_sent)
            {
                self.publish_enable(true);
                self.enable_sent = true;
                self.wait_elapsed = 0.0;
            }

            self.wait_elapsed += self.dt_;
        }

        transition
        {
            if (self.walk_active)
            {
                self.elapsed = 0.0;
                goto(running);
            }

            if (self.wait_elapsed > START_TIMEOUT)
            {
                RCLCPP_ERROR(
                    self.node_->get_logger(),
                    "Walk: walk_node no respondio, revisa que este corriendo y que lleguen los sensores"
                );
                goto(stopping);
            }

            stay;
        }

    end_state(starting)

    state(running)

        action
        {
            self.elapsed += self.dt_;

            if (!self.follow_cmd_vel)
                self.publish_command(self.vx, self.vy, self.vtheta);
        }

        transition
        {
            if (!self.walk_active)
                goto(finished);

            if (!self.follow_cmd_vel &&
                self.duration > 0.0 &&
                self.elapsed >= self.duration)
                goto(stopping);

            stay;
        }

    end_state(running)

    state(stopping)

        action
        {
            if (!self.stop_sent)
            {
                self.publish_command(0.0, 0.0, 0.0);
                self.publish_enable(false);
                self.stop_sent = true;
                self.wait_elapsed = 0.0;
            }

            self.wait_elapsed += self.dt_;
        }

        transition
        {
            if (!self.walk_active || self.wait_elapsed > STOP_TIMEOUT)
                goto(finished);

            stay;
        }

    end_state(stopping)

    state(finished)

        action
        {
            self.finish();
        }

        transition
        {
            stay;
        }

    end_state(finished)
};

#include "nao_action_module/state_macros_off.hpp"
