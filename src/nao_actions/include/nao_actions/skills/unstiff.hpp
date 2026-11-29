#pragma once

#include <array>
#include <cstdint>
#include <algorithm>
#include <cmath>

#include "nao_action_module/action_module.hpp"
#include "nao_action_module/state_macros.hpp"

#include "nao_lola_command_msgs/msg/joint_positions.hpp"
#include "nao_lola_command_msgs/msg/joint_stiffnesses.hpp"
#include "nao_lola_command_msgs/msg/joint_indexes.hpp"

#include "nao_lola_sensor_msgs/msg/joint_positions.hpp"

class Unstiff : public ActionModule
{
public:
    using Self = Unstiff;
    using JointPositions = nao_lola_command_msgs::msg::JointPositions;
    using JointStiffnesses = nao_lola_command_msgs::msg::JointStiffnesses;
    using SensorPositions = nao_lola_sensor_msgs::msg::JointPositions;

    static constexpr size_t NUM_JOINTS = 25;
    static constexpr double STIFFNESS = 0.3;

    static constexpr double deg(double value)
    {
        return value * 3.14159265358979323846 / 180.0;
    }

    double elapsed = 0.0;
    int phase = 0;
    int release_count = 0;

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

    std::array<float, NUM_JOINTS> current_positions{};
    std::array<float, NUM_JOINTS> start_positions{};

    const std::array<float, NUM_JOINTS> keyframe1 = {
        0.0f, 0.0f,

        deg(41), deg(9), deg(5), deg(-3), deg(-90),

        0.0f, 0.0f, deg(-50), deg(121), deg(-68), 0.0f,

        0.0f, deg(-50), deg(121), deg(-68), 0.0f,

        deg(41), deg(-9), deg(-5), deg(3), deg(90),

        0.0f, 0.0f
    };

    const std::array<float, NUM_JOINTS> keyframe2 = {
        0.0f, 0.0f,

        deg(51), deg(3), deg(15), deg(-36), deg(-90),

        0.0f, 0.0f, deg(-50), deg(121), deg(-68), 0.0f,

        0.0f, deg(-50), deg(121), deg(-68), 0.0f,

        deg(51), deg(-3), deg(-15), deg(36), deg(90),

        0.0f, 0.0f
    };

    rclcpp::Publisher<JointPositions>::SharedPtr position_pub;
    rclcpp::Publisher<JointStiffnesses>::SharedPtr stiffness_pub;
    rclcpp::Subscription<SensorPositions>::SharedPtr position_sub;

    explicit Unstiff(rclcpp::Node *node, const std::string &parameters)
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
                    current_positions[i] = msg->positions[indexes[i]];

                received_positions = true;
            }
        );
    }

    void publish_stiffness(bool release_all)
    {
        JointStiffnesses msg;

        msg.indexes.assign(indexes.begin(), indexes.end());

        msg.stiffnesses.assign(
            NUM_JOINTS,
            release_all ? 0.0f : static_cast<float>(STIFFNESS)
        );

        stiffness_pub->publish(msg);
    }

    void publish_position(
        const std::array<float, NUM_JOINTS>& positions)
    {
        JointPositions msg;

        msg.indexes.assign(indexes.begin(), indexes.end());
        msg.positions.assign(positions.begin(), positions.end());

        position_pub->publish(msg);
    }

    void initialize()
    {
        start_positions = current_positions;
        elapsed = 0.0;
        phase = 0;
        release_count = 0;
        initialized = true;

        publish_stiffness(false);
    }

    void move_to(
        const std::array<float, NUM_JOINTS>& target,
        double duration)
    {
        elapsed += dt_;

        double t = std::clamp(elapsed / duration, 0.0, 1.0);
        double alpha = 0.5 - 0.5 * std::cos(3.141592653589793 * t);

        std::array<float, NUM_JOINTS> positions{};

        for (size_t i = 0; i < NUM_JOINTS; ++i)
        {
            positions[i] = static_cast<float>(
                start_positions[i] +
                alpha * (target[i] - start_positions[i])
            );
        }

        publish_position(positions);
    }

    void next_phase()
    {
        elapsed = 0.0;
        ++phase;
        start_positions = phase == 1 ? keyframe1 : keyframe2;
    }

    initial_state(publish_topics)

        action
        {
            if (!self.received_positions)
                return;

            if (!self.initialized)
                self.initialize();
        }

        transition
        {
            if (self.initialized)
                goto(sit_down);

            stay;
        }

    end_state(publish_topics)

    state(sit_down)

        action
        {
            if (self.phase == 0)
            {
                self.move_to(self.keyframe1, 1.5);

                if (self.elapsed >= 1.5)
                    self.next_phase();
            }
            else if (self.phase == 1)
            {
                self.move_to(self.keyframe2, 1.0);

                if (self.elapsed >= 1.0)
                    self.next_phase();
            }
            else if (self.phase == 2)
            {
                self.publish_stiffness(true);

                if (++self.release_count >= 5)
                {
                    self.finish();
                    self.phase = 3;
                }
            }
        }

        transition
        {
            stay;
        }

    end_state(sit_down)
};

#include "nao_action_module/state_macros_off.hpp"