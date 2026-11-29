#pragma once

#include <cmath>
#include <algorithm>
#include <array>
#include <cstdint>

#include "nao_action_module/action_module.hpp"
#include "nao_action_module/state_macros.hpp"

#include "nao_lola_command_msgs/msg/joint_positions.hpp"
#include "nao_lola_command_msgs/msg/joint_stiffnesses.hpp"
#include "nao_lola_command_msgs/msg/joint_indexes.hpp"

#include "nao_lola_sensor_msgs/msg/joint_positions.hpp"
#include "nao_lola_sensor_msgs/msg/joint_indexes.hpp"

class Stand : public ActionModule
{
public:

    using Self = Stand;

    using JointPositions =
        nao_lola_command_msgs::msg::JointPositions;

    using JointStiffnesses =
        nao_lola_command_msgs::msg::JointStiffnesses;

    using SensorPositions =
        nao_lola_sensor_msgs::msg::JointPositions;

    static constexpr size_t NUM_JOINTS = 25;

    static constexpr double DURATION = 3.0;

    double stiffness = 0.6;

    double elapsed = 0.0;

    bool received_positions = false;
    bool initialized = false;
    bool finished_once = false;

    std::array<uint8_t, NUM_JOINTS> indexes = {
        nao_lola_command_msgs::msg::JointIndexes::HEADYAW,
        nao_lola_command_msgs::msg::JointIndexes::HEADPITCH,

        nao_lola_command_msgs::msg::JointIndexes::LSHOULDERPITCH,
        nao_lola_command_msgs::msg::JointIndexes::LSHOULDERROLL,
        nao_lola_command_msgs::msg::JointIndexes::LELBOWYAW,
        nao_lola_command_msgs::msg::JointIndexes::LELBOWROLL,
        nao_lola_command_msgs::msg::JointIndexes::LWRISTYAW,

        nao_lola_command_msgs::msg::JointIndexes::LHIPYAWPITCH,
        nao_lola_command_msgs::msg::JointIndexes::LHIPROLL,
        nao_lola_command_msgs::msg::JointIndexes::LHIPPITCH,
        nao_lola_command_msgs::msg::JointIndexes::LKNEEPITCH,
        nao_lola_command_msgs::msg::JointIndexes::LANKLEPITCH,
        nao_lola_command_msgs::msg::JointIndexes::LANKLEROLL,

        nao_lola_command_msgs::msg::JointIndexes::RHIPROLL,
        nao_lola_command_msgs::msg::JointIndexes::RHIPPITCH,
        nao_lola_command_msgs::msg::JointIndexes::RKNEEPITCH,
        nao_lola_command_msgs::msg::JointIndexes::RANKLEPITCH,
        nao_lola_command_msgs::msg::JointIndexes::RANKLEROLL,

        nao_lola_command_msgs::msg::JointIndexes::RSHOULDERPITCH,
        nao_lola_command_msgs::msg::JointIndexes::RSHOULDERROLL,
        nao_lola_command_msgs::msg::JointIndexes::RELBOWYAW,
        nao_lola_command_msgs::msg::JointIndexes::RELBOWROLL,
        nao_lola_command_msgs::msg::JointIndexes::RWRISTYAW,

        nao_lola_command_msgs::msg::JointIndexes::LHAND,
        nao_lola_command_msgs::msg::JointIndexes::RHAND
    };

    std::array<float, NUM_JOINTS> targets = {
        0.0f,
        0.0f,

        1.642f,
        0.122173f,
        0.0f,
        -0.034907f,
        -1.570796f,

        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,

        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,

        1.642f,
        -0.122173f,
        0.0f,
        -0.034907f,
        1.570796f,

        0.0f,
        0.0f
    };

    std::array<float, NUM_JOINTS> initial_positions{};

    std::array<float, NUM_JOINTS> current_positions{};

    rclcpp::Publisher<JointPositions>::SharedPtr position_pub;

    rclcpp::Publisher<JointStiffnesses>::SharedPtr stiffness_pub;

    rclcpp::Subscription<SensorPositions>::SharedPtr position_sub;


    explicit Stand(rclcpp::Node *node, const std::string &parameters)
        : ActionModule(node)
    {
        position_pub = node->create_publisher<JointPositions>(
            "/effectors/joint_positions", 10
        );

        stiffness_pub = node->create_publisher<JointStiffnesses>(
            "/effectors/joint_stiffnesses", 10
        );

        position_sub = node->create_subscription<SensorPositions>(
            "/sensors/joint_positions",
            10,
            [this](const SensorPositions::SharedPtr msg)
            {
                if (msg->positions.size() < NUM_JOINTS)
                    return;

                for (size_t i = 0; i < NUM_JOINTS; ++i)
                {
                    current_positions[i] =
                        msg->positions[indexes[i]];
                }

                received_positions = true;
            }
        );
    }


    void publish_stiffness()
    {
        JointStiffnesses msg;

        msg.indexes.assign(
            indexes.begin(),
            indexes.end()
        );

        msg.stiffnesses.assign(
            NUM_JOINTS,
            static_cast<float>(stiffness)
        );

        stiffness_pub->publish(msg);
    }


    void publish_position(
        const std::array<float, NUM_JOINTS>& positions)
    {
        JointPositions msg;

        msg.indexes.assign(
            indexes.begin(),
            indexes.end()
        );

        msg.positions.assign(
            positions.begin(),
            positions.end()
        );

        position_pub->publish(msg);
    }


    void initialize_positions()
    {
        for (size_t i = 0; i < NUM_JOINTS; ++i)
        {
            initial_positions[i] = current_positions[i];
        }

        initialized = true;
    }


    void interpolate()
    {
        elapsed += dt_;

        const double t = std::min(
            elapsed / DURATION,
            1.0
        );

        const double alpha =
            t * t * (3.0 - 2.0 * t);

        std::array<float, NUM_JOINTS> positions{};

        for (size_t i = 0; i < NUM_JOINTS; ++i)
        {
            positions[i] = static_cast<float>(
                initial_positions[i] +
                alpha * (
                    targets[i] -
                    initial_positions[i]
                )
            );
        }

        publish_position(positions);
    }


    initial_state(publish_topics)

        action
        {
            if (!self.received_positions)
                return;

            if (!self.initialized)
            {
                self.initialize_positions();
                self.publish_stiffness();
            }
        }

        transition
        {
            if (self.initialized)
                goto(interpolate);

            stay;
        }

    end_state(publish_topics)


    state(interpolate)

        action
        {
            self.interpolate();
        }

        transition
        {
            if (self.elapsed >= DURATION)
                goto(done);

            stay;
        }

    end_state(interpolate)


    state(done)

        action
        {
            if (!self.finished_once)
            {
                self.publish_position(self.targets);

                self.finish();

                self.finished_once = true;
            }
        }

        transition
        {
            stay;
        }

    end_state(done)
};

#include "nao_action_module/state_macros_off.hpp"