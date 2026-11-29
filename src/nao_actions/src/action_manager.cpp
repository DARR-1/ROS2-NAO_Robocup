
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nao_interfaces/action/execute_behavior.hpp"

#include "nao_action_module/action_module.hpp"

#include "nao_actions/skills/unstiff.hpp"
#include "nao_actions/skills/look_to.hpp"
#include "nao_actions/skills/stand.hpp"
#include "nao_actions/skills/walk.hpp"

#include "nao_actions/behaviors/keys.hpp"

#include "nao_action_module/state_macros.hpp"

class ActionManager : public ActionModule
{
public:
    using Self = ActionManager;

    using ActionFactory =
        std::function<std::unique_ptr<ActionModule>(rclcpp::Node *, const std::string &)>;

    ActionManager(rclcpp::Node *node)
        : ActionModule(node, true)
    {
        action_modules_ = {
            {"unstiff", [](rclcpp::Node *node, const std::string &parameters) {
                return std::make_unique<Unstiff>(node, parameters);
            }},
            {"lookTo", [](rclcpp::Node *node, const std::string &parameters) {
                return std::make_unique<LookTo>(node, parameters);
            }},
            {"stand", [](rclcpp::Node *node, const std::string &parameters) {
                return std::make_unique<Stand>(node, parameters);
            }},
            {"walk", [](rclcpp::Node *node, const std::string &parameters) {
                return std::make_unique<Walk>(node, parameters);
            }},
            {"keys", [](rclcpp::Node *node, const std::string &parameters) {
                return std::make_unique<Keys>(node, parameters);
            }}
        };
    }

    bool has_behavior(const std::string &behavior) const
    {
        return action_modules_.find(behavior) != action_modules_.end();
    }

    uint64_t request_behavior(
        const std::string &behavior,
        const std::string &parameters)
    {
        if (!has_behavior(behavior))
        {
            return 0;
        }

        std::lock_guard<std::mutex> lock(request_mutex_);

        if (request_pending_ || active_generation_ != completed_generation_)
        {
            return 0;
        }

        ++next_generation_;

        pending_generation_ = next_generation_;
        pending_behavior_ = behavior;
        pending_parameters_ = parameters;
        request_pending_ = true;

        active_generation_ = next_generation_;
        current_behavior_ = behavior;

        return active_generation_;
    }

    void request_stop(uint64_t generation)
    {
        std::lock_guard<std::mutex> lock(request_mutex_);

        if (generation == active_generation_ &&
            generation != completed_generation_)
        {
            stop_generation_ = generation;
        }
    }

    bool is_finished(uint64_t generation)
    {
        std::lock_guard<std::mutex> lock(request_mutex_);
        return generation == completed_generation_;
    }

    std::string get_current_behavior(uint64_t generation)
    {
        std::lock_guard<std::mutex> lock(request_mutex_);

        if (generation != active_generation_ ||
            generation == completed_generation_)
        {
            return "";
        }

        return current_behavior_;
    }

private:
    std::unordered_map<std::string, ActionFactory> action_modules_;

    std::unique_ptr<ActionModule> running_action_;

    std::mutex request_mutex_;

    std::string pending_behavior_;
    std::string pending_parameters_;
    std::string current_behavior_;

    uint64_t next_generation_ = 0;
    uint64_t pending_generation_ = 0;
    uint64_t active_generation_ = 0;
    uint64_t completed_generation_ = 0;
    uint64_t stop_generation_ = 0;

    bool request_pending_ = false;

    void complete_behavior(uint64_t generation)
    {
        std::lock_guard<std::mutex> lock(request_mutex_);

        if (generation == active_generation_)
        {
            current_behavior_.clear();
            completed_generation_ = generation;
        }
    }

    void process_requests()
    {
        std::string behavior;
        std::string parameters;

        uint64_t requested_generation = 0;
        uint64_t requested_stop_generation = 0;

        {
            std::lock_guard<std::mutex> lock(request_mutex_);

            if (request_pending_)
            {
                behavior = pending_behavior_;
                parameters = pending_parameters_;
                requested_generation = pending_generation_;

                request_pending_ = false;
                pending_behavior_.clear();
                pending_parameters_.clear();
            }

            requested_stop_generation = stop_generation_;
            stop_generation_ = 0;
        }

        if (requested_stop_generation != 0 &&
            requested_stop_generation == active_generation_)
        {
            running_action_.reset();
            complete_behavior(requested_stop_generation);
            return;
        }

        if (requested_generation == 0)
        {
            return;
        }

        auto it = action_modules_.find(behavior);

        if (it == action_modules_.end())
        {
            running_action_.reset();
            complete_behavior(requested_generation);
            return;
        }

        running_action_ = it->second(node_, parameters);

        if (!running_action_)
        {
            complete_behavior(requested_generation);
            return;
        }

        (void)parameters;
    }

    initial_state(start)
        action
        {
            RCLCPP_INFO(
                self.node_->get_logger(),
                "Behavior manager listo");
        }

        transition
        {
            goto(stopped);
        }
    end_state(start)

    state(running)
        action
        {
            self.process_requests();

            if (self.running_action_)
            {
                self.running_action_->update();
            }
        }

        transition
        {
            if (!self.running_action_)
            {
                goto(stopped);
            }

            if (self.running_action_->is_finished())
            {
                self.running_action_.reset();

                uint64_t generation;

                {
                    std::lock_guard<std::mutex> lock(self.request_mutex_);
                    generation = self.active_generation_;
                }

                self.complete_behavior(generation);

                goto(stopped);
            }

            stay;
        }
    end_state(running)

    state(stopped)
        action
        {
            self.process_requests();
        }

        transition
        {
            if (self.running_action_)
            {
                goto(running);
            }

            stay;
        }
    end_state(stopped)
};

#include "nao_action_module/state_macros_off.hpp"

class ActionServer : public rclcpp::Node
{
public:
    using ExecuteBehavior = nao_interfaces::action::ExecuteBehavior;

    using GoalHandleExecuteBehavior =
        rclcpp_action::ServerGoalHandle<ExecuteBehavior>;

    ActionServer(
        const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
        : Node("action_server", options)
    {
        RCLCPP_INFO(this->get_logger(), "Action server listo");

        action_manager_ = std::make_shared<ActionManager>(this);

        action_server_ = rclcpp_action::create_server<ExecuteBehavior>(
            this,
            "executeBehavior",
            std::bind(
                &ActionServer::handle_goal,
                this,
                std::placeholders::_1,
                std::placeholders::_2),
            std::bind(
                &ActionServer::handle_cancel,
                this,
                std::placeholders::_1),
            std::bind(
                &ActionServer::handle_accepted,
                this,
                std::placeholders::_1));
    }

    ~ActionServer()
    {
        if (worker_.joinable())
        {
            worker_.join();
        }
    }

private:
    rclcpp_action::Server<ExecuteBehavior>::SharedPtr action_server_;
    std::shared_ptr<ActionManager> action_manager_;

    std::atomic<bool> goal_active_{false};
    std::thread worker_;

    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID &uuid,
        std::shared_ptr<const ExecuteBehavior::Goal> goal)
    {
        (void)uuid;

        RCLCPP_INFO(
            this->get_logger(),
            "Recibido goal request con nombre %s",
            goal->behavior_name.c_str());

        if (!action_manager_->has_behavior(goal->behavior_name))
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Behavior desconocido: %s",
                goal->behavior_name.c_str());

            return rclcpp_action::GoalResponse::REJECT;
        }

        bool expected = false;

        if (!goal_active_.compare_exchange_strong(expected, true))
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Ya existe un behavior en ejecucion");

            return rclcpp_action::GoalResponse::REJECT;
        }

        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandleExecuteBehavior> goal_handle)
    {
        RCLCPP_INFO(
            this->get_logger(),
            "Recibida solicitud de cancelacion");

        (void)goal_handle;

        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(
        const std::shared_ptr<GoalHandleExecuteBehavior> goal_handle)
    {
        if (worker_.joinable())
        {
            worker_.join();
        }

        worker_ = std::thread(
            &ActionServer::execute,
            this,
            goal_handle);
    }

    void execute(
        const std::shared_ptr<GoalHandleExecuteBehavior> goal_handle)
    {
        struct GoalGuard
        {
            std::atomic<bool> &active;

            ~GoalGuard()
            {
                active.store(false);
            }
        };

        GoalGuard guard{goal_active_};

        const auto goal = goal_handle->get_goal();

        auto feedback =
            std::make_shared<ExecuteBehavior::Feedback>();

        auto result =
            std::make_shared<ExecuteBehavior::Result>();

        RCLCPP_INFO(
            this->get_logger(),
            "Ejecutando behavior: %s",
            goal->behavior_name.c_str());

        const uint64_t generation =
            action_manager_->request_behavior(
                goal->behavior_name,
                goal->parameters);

        if (generation == 0)
        {
            result->success = false;
            result->message =
                "Behavior no valido o no pudo iniciarse";

            goal_handle->abort(result);
            return;
        }

        while (rclcpp::ok())
        {
            if (goal_handle->is_canceling())
            {
                action_manager_->request_stop(generation);

                while (rclcpp::ok() &&
                       !action_manager_->is_finished(generation))
                {
                    std::this_thread::sleep_for(
                        std::chrono::milliseconds(12));
                }

                result->success = false;
                result->message = "Behavior cancelado";

                goal_handle->canceled(result);
                return;
            }

            feedback->current_behavior =
                action_manager_->get_current_behavior(generation);

            feedback->status = "RUNNING";

            goal_handle->publish_feedback(feedback);

            if (action_manager_->is_finished(generation))
            {
                result->success = true;
                result->message = "Behavior completado";

                goal_handle->succeed(result);

                RCLCPP_INFO(
                    this->get_logger(),
                    "Behavior completado: %s",
                    goal->behavior_name.c_str());

                return;
            }

            std::this_thread::sleep_for(
                std::chrono::milliseconds(12));
        }

        action_manager_->request_stop(generation);

        result->success = false;
        result->message = "ROS shutdown";

        if (rclcpp::ok())
        {
            goal_handle->abort(result);
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<ActionServer>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
