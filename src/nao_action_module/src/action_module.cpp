#include "nao_action_module/action_module.hpp"

#include <chrono>

    State::State(ActionModule & module, const std::string & n, bool initial) : name(n) {
    if (initial) {
        module.add_initial_state(this);
    } else {
        module.add_state(this);
    }
    }

std::string State::transition() {
    return name;
}

ActionModule::ActionModule(rclcpp::Node * node, bool run_loop) : node_(node), run_loop_(run_loop) {
    if (run_loop_) {
        //update_sub_ =
        // node->create_subscription<
        //     nao_lola_sensor_msgs::msg::JointPositions>(
        //     "/sensors/joint_positions",
        //     rclcpp::SensorDataQoS(),
        //     [this](const nao_lola_sensor_msgs::msg::JointPositions::SharedPtr msg)
        //     {
        //         this->update();
        //     });

        timer_ = node->create_wall_timer(std::chrono::milliseconds(4), [this]() {
            this->update();
        });
    }
}

ActionModule::~ActionModule() {
    if (timer_) {
        timer_->cancel();
    }
}

void ActionModule::add_state(State * state) {
    states_[state->name] = state;
}

void ActionModule::add_initial_state(State * state) {
    states_[state->name] = state;
    actual_state_ = state->name;
}

void ActionModule::update() {
    const auto now = std::chrono::steady_clock::now();

    dt_ = have_last_update_
        ? std::min(std::chrono::duration<double>(now - last_update_).count(), 0.05)
        : 0.0;
    last_update_ = now;
    have_last_update_ = true;


    if (ActionModule::actual_state_.empty()) {
        return;
    }

    ActionModule::states_.at(ActionModule::actual_state_)->action();

    std::string next = ActionModule::states_.at(ActionModule::actual_state_)->transition();
    if (ActionModule::states_.count(next)) {
        ActionModule::actual_state_ = next;
    } else {
        RCLCPP_ERROR_THROTTLE(ActionModule::node_->get_logger(), *ActionModule::node_->get_clock(), 2000, "Estado inexistente: %s", next.c_str());
    }
}