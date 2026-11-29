#pragma once

#include <array>
#include <memory>
#include <string>

#include <nlohmann/json.hpp>

#include "nao_action_module/action_module.hpp"
#include "nao_action_module/state_macros.hpp"

#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/int32.hpp"

#include "nao_actions/skills/stand.hpp"
#include "nao_actions/skills/unstiff.hpp"

class Keys : public ActionModule
{
public:
    using Self = Keys;

    double hold_time = 1.0;

    int chest_count = 0;
    int last_chest_count = 0;
    bool chest_received = false;

    std::array<float, 3> head_durations = {0.0f, 0.0f, 0.0f};
    bool head_armed = false;

    std::unique_ptr<ActionModule> child;

    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr chest_sub;
    std::array<rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr, 3> head_subs;

    Keys(
        rclcpp::Node *node,
        const std::string &parameters)
        : ActionModule(node)
    {
        parse_parameters(parameters);

        chest_sub = node->create_subscription<std_msgs::msg::Int32>(
            "/keys/chest/count",
            10,
            [this](const std_msgs::msg::Int32::SharedPtr msg) {
                chest_count = msg->data;

                if (!chest_received)
                {
                    last_chest_count = msg->data;
                    chest_received = true;
                }
            }
        );

        const std::array<std::string, 3> names = {
            "head_front", "head_middle", "head_rear"
        };

        for (size_t i = 0; i < names.size(); ++i)
        {
            head_subs[i] = node->create_subscription<std_msgs::msg::Float32>(
                "/keys/" + names[i] + "/duration",
                10,
                [this, i](const std_msgs::msg::Float32::SharedPtr msg) {
                    head_durations[i] = msg->data;
                }
            );
        }

        RCLCPP_INFO(
            node->get_logger(),
            "Keys iniciado: hold_time=%.2f",
            hold_time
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

            if (json.is_object() &&
                json.contains("hold_time") &&
                json["hold_time"].is_number())
            {
                const double candidate = json["hold_time"].get<double>();

                if (candidate > 0.0)
                    hold_time = candidate;
            }
        }
        catch (const nlohmann::json::exception &e)
        {
            RCLCPP_ERROR(
                node_->get_logger(),
                "Keys: error interpretando parametros JSON: %s",
                e.what()
            );
        }
    }

    bool head_all_held() const
    {
        for (const auto d : head_durations)
        {
            if (d < hold_time)
                return false;
        }

        return true;
    }

    bool head_any_released() const
    {
        for (const auto d : head_durations)
        {
            if (d <= 0.0f)
                return true;
        }

        return false;
    }

public:

    void sync_buttons()
    {
        last_chest_count = chest_count;
        head_armed = false;
    }

    void start_child(const std::string &name)
    {
        RCLCPP_INFO(
            node_->get_logger(),
            "Keys: ejecutando '%s'",
            name.c_str()
        );

        if (name == "stand")
            child = std::make_unique<Stand>(node_, "");
        else if (name == "unstiff")
            child = std::make_unique<Unstiff>(node_, "");
    }

    void check_buttons()
    {
        if (chest_count > last_chest_count)
        {
            last_chest_count = chest_count;
            start_child("stand");
            return;
        }

        last_chest_count = chest_count;

        if (head_any_released())
            head_armed = true;

        if (head_armed && head_all_held())
        {
            head_armed = false;
            start_child("unstiff");
        }
    }

    initial_state(listening)

        action {
            self.check_buttons();
        }

        transition {
            if (self.child)
                goto(executing);

            stay;
        }

    end_state(listening)

    state(executing)

        action {
            self.child->update();
        }

        transition {
            if (self.child->is_finished())
            {
                self.child.reset();
                self.sync_buttons();
                goto(listening);
            }

            stay;
        }

    end_state(executing)
};

#include "nao_action_module/state_macros_off.hpp"