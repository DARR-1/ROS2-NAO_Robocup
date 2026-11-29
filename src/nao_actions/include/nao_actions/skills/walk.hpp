#pragma once

#include <cmath>
#include <string>

#include <nlohmann/json.hpp>

#include "nao_action_module/action_module.hpp"
#include "nao_action_module/state_macros.hpp"

class Walk : public ActionModule
{
public:
    using Self = Walk;

    double vx = 0.0;
    double vy = 0.0;
    double vtheta = 0.0;

    bool parameters_valid = false;

    explicit Walk(
        rclcpp::Node *node,
        const std::string &parameters)
        : ActionModule(node)
    {
        parse_parameters(parameters);
    }

private:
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

            parameters_valid = valid_x && valid_y && valid_theta;

            if (!parameters_valid)
                return;

            RCLCPP_INFO(
                node_->get_logger(),
                "Walk: solicitud validada vx=%.3f vy=%.3f vtheta=%.3f",
                vx,
                vy,
                vtheta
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

            goto(finished);
        }

    end_state(validate)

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