#ifndef MICIPSA_BEHAVIOR_ACTION_ACTION_CLIENT_NODE_H
#define MICIPSA_BEHAVIOR_ACTION_ACTION_CLIENT_NODE_H

#include <chrono>
#include <exception>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "behaviortree_cpp/action_node.h"

namespace micipsa_behavior {

/// Behavior tree action node that sends one goal to a ROS 2 action server per run and
/// reports the goal outcome as the node status.
///
/// Derived classes provide only the goal and, optionally, a feedback callback. The base
/// owns the goal lifecycle, including cancellation on halt, whether the goal was already
/// accepted or is still waiting for the server's response.
///
/// Threading rule: every member of this class is touched only on the tick thread, meaning
/// the thread that calls onStart, onRunning and onHalted. The only state shared with the
/// executor thread is the GoalContext, which is touched by the tick thread and by one
/// executor callback, always under its mutex. Executor callbacks never capture `this`, so
/// a callback that arrives after the node was halted or destroyed cannot reach it.
///
/// @tparam ActionT ROS 2 action type, such as nav2_msgs::action::DockRobot.
template <typename ActionT>
class ActionClientNode : public BT::StatefulActionNode {
   public:
    /// Read the ROS node from the blackboard and create the action client.
    ///
    /// @param name Name of this behavior tree node instance.
    /// @param config Behavior tree node configuration. Its blackboard must hold the
    ///     rclcpp::Node::SharedPtr under the key "node".
    /// @param action_name Name of the action server, such as "/dock_robot".
    /// @param label Human-readable name of the action used in log messages, such as "Dock".
    /// @throws std::runtime_error If the blackboard has no "node" entry or it is null.
    ActionClientNode(const std::string &name,
                     const BT::NodeConfig &config,
                     const std::string &action_name,
                     const std::string &label)
        : BT::StatefulActionNode(name, config), label_(label) {
        if (!config.blackboard->get("node", node_) || !node_) {
            throw std::runtime_error("Failed to get ROS2 node from blackboard key 'node'");
        }

        action_client_ = rclcpp_action::create_client<ActionT>(node_, action_name);

        RCLCPP_INFO(node_->get_logger(), "%s action client created", label_.c_str());
    }

    /// Build the goal and send it to the action server without blocking.
    ///
    /// @return RUNNING when the goal was sent, FAILURE when the goal could not be built or
    ///     the action server is not ready.
    BT::NodeStatus onStart() final {
        std::optional<Goal> goal = createGoal();
        if (!goal) {
            return BT::NodeStatus::FAILURE;
        }

        if (!action_client_->action_server_is_ready()) {
            RCLCPP_ERROR(node_->get_logger(), "%s action server unavailable", label_.c_str());
            return BT::NodeStatus::FAILURE;
        }

        // Each goal gets its own context, so a late response from a halted goal can only
        // reach that goal's context and never the current run.
        goal_context_ = std::make_shared<GoalContext>();

        typename rclcpp_action::Client<ActionT>::SendGoalOptions goal_options;
        // The client is captured weakly because it owns this callback until the response.
        goal_options.goal_response_callback =
            [weak_client = std::weak_ptr<rclcpp_action::Client<ActionT>>(action_client_),
             context = goal_context_,
             logger = node_->get_logger(),
             label = label_](const typename GoalHandle::SharedPtr &goal_handle) {
                if (!goal_handle) {
                    return;
                }
                bool is_cancel_due = false;
                {
                    std::lock_guard<std::mutex> lock(context->mutex);
                    context->goal_handle = goal_handle;
                    if (context->is_halted && !context->is_cancel_requested) {
                        context->is_cancel_requested = true;
                        is_cancel_due = true;
                    }
                }
                if (is_cancel_due) {
                    RCLCPP_INFO(logger,
                                "%s goal accepted after halt, sending cancel",
                                label.c_str());
                    requestCancel(weak_client, goal_handle, logger, label);
                }
            };
        goal_options.feedback_callback = createFeedbackCallback();
        // No result_callback: rclcpp only makes a goal handle result-aware through it, and a
        // result-aware handle can be erased from the client before onRunning asks for the
        // result. The single async_get_result call in onRunning then never sees an erased
        // handle.

        goal_future_ = action_client_->async_send_goal(*goal, goal_options);
        result_future_.reset();
        return BT::NodeStatus::RUNNING;
    }

    /// Poll the goal response and result without blocking.
    ///
    /// @return RUNNING while the goal is pending or active, SUCCESS when the goal
    ///     succeeded, FAILURE when it was rejected, aborted or canceled.
    BT::NodeStatus onRunning() final {
        // rclcpp sets the future before it runs the goal-response callback, so the tick
        // thread reads the handle from the future and does not rely on the callback order.
        if (!isReady(*goal_future_)) {
            return BT::NodeStatus::RUNNING;
        }

        const typename GoalHandle::SharedPtr goal_handle = goal_future_->get();
        if (!goal_handle) {
            RCLCPP_ERROR(node_->get_logger(), "%s goal rejected", label_.c_str());
            clearGoal();
            return BT::NodeStatus::FAILURE;
        }

        if (!result_future_) {
            RCLCPP_INFO(node_->get_logger(), "%s Goal Accepted", label_.c_str());
            try {
                result_future_ = action_client_->async_get_result(goal_handle);
            } catch (const std::exception &ex) {
                RCLCPP_ERROR(node_->get_logger(),
                             "%s result request failed: %s, failing the node",
                             label_.c_str(),
                             ex.what());
                clearGoal();
                return BT::NodeStatus::FAILURE;
            } catch (...) {
                // async_get_result rethrows the handle's invalidate_exception_, which is a
                // std::exception_ptr and not a std::exception.
                RCLCPP_ERROR(node_->get_logger(),
                             "%s result request failed, failing the node",
                             label_.c_str());
                clearGoal();
                return BT::NodeStatus::FAILURE;
            }
            return BT::NodeStatus::RUNNING;
        }

        if (!isReady(*result_future_)) {
            return BT::NodeStatus::RUNNING;
        }

        typename GoalHandle::WrappedResult result;
        try {
            result = result_future_->get();
        } catch (const std::exception &ex) {
            RCLCPP_ERROR(node_->get_logger(),
                         "%s result unavailable: %s, failing the node",
                         label_.c_str(),
                         ex.what());
            clearGoal();
            return BT::NodeStatus::FAILURE;
        }
        clearGoal();

        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(node_->get_logger(), "%s succeeded", label_.c_str());
                return BT::NodeStatus::SUCCESS;

            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(node_->get_logger(), "%s aborted", label_.c_str());
                return BT::NodeStatus::FAILURE;

            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(node_->get_logger(), "%s canceled", label_.c_str());
                return BT::NodeStatus::FAILURE;

            default:
                RCLCPP_ERROR(node_->get_logger(),
                             "Unknown %s result code: %d",
                             label_.c_str(),
                             static_cast<int>(result.code));
                return BT::NodeStatus::FAILURE;
        }
    }

    /// Cancel the current goal, including a goal the server has not accepted yet, and
    /// discard any late callback from it.
    void onHalted() final {
        RCLCPP_WARN(node_->get_logger(), "%s node halted", label_.c_str());

        if (goal_context_) {
            // The handle comes from the context, not the future, because no tick may have
            // run since the goal was accepted.
            typename GoalHandle::SharedPtr goal_handle_to_cancel;
            {
                std::lock_guard<std::mutex> lock(goal_context_->mutex);
                goal_context_->is_halted = true;
                const bool has_result = result_future_ && isReady(*result_future_);
                if (goal_context_->goal_handle && !has_result &&
                    !goal_context_->is_cancel_requested) {
                    goal_context_->is_cancel_requested = true;
                    goal_handle_to_cancel = goal_context_->goal_handle;
                }
            }
            if (goal_handle_to_cancel) {
                requestCancel(action_client_, goal_handle_to_cancel, node_->get_logger(), label_);
            }
        }

        clearGoal();
    }

   protected:
    using Goal = typename ActionT::Goal;
    using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

    /// Build the goal for the current run from the node's inputs.
    ///
    /// Called on the tick thread from onStart. Implementations log the reason and return
    /// std::nullopt when a required input is missing.
    ///
    /// @return The goal to send, or std::nullopt to fail the node without sending a goal.
    virtual std::optional<Goal> createGoal() = 0;

    /// Create the feedback callback passed with the goal.
    ///
    /// The callback runs on the executor thread, so it must not capture `this`. Capture
    /// copies, such as the logger, instead.
    ///
    /// @return The feedback callback, or nullptr to ignore feedback. Default is nullptr.
    virtual typename GoalHandle::FeedbackCallback createFeedbackCallback() const { return nullptr; }

    /// @return The ROS node read from the blackboard. Never null.
    const rclcpp::Node::SharedPtr &node() const { return node_; }

   private:
    /// State shared between the tick thread and the goal-response callback of one goal.
    struct GoalContext {
        std::mutex mutex;
        bool is_halted = false;
        bool is_cancel_requested = false;
        typename GoalHandle::SharedPtr goal_handle;
    };

    /// Send a cancel request for a goal if the action client still exists.
    ///
    /// Safe to call from the tick thread or the executor thread, and never throws. Callers
    /// call it outside the context mutex, because the cancel request takes the client's
    /// own lock and may block on the middleware.
    ///
    /// @param client Action client that sent the goal. Nothing is sent if it has expired.
    /// @param goal_handle Handle of the goal to cancel.
    /// @param logger Logger used to report the cancel request.
    /// @param label Human-readable name of the action used in log messages.
    static void requestCancel(const std::weak_ptr<rclcpp_action::Client<ActionT>> &client,
                              const typename GoalHandle::SharedPtr &goal_handle,
                              const rclcpp::Logger &logger,
                              const std::string &label) {
        const auto action_client = client.lock();
        if (!action_client) {
            return;
        }
        try {
            action_client->async_cancel_goal(goal_handle);
        } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
            RCLCPP_DEBUG(logger, "%s goal already finished, no cancel sent", label.c_str());
        } catch (const std::exception &ex) {
            RCLCPP_ERROR(logger,
                         "%s cancel request failed: %s, the goal may keep running",
                         label.c_str(),
                         ex.what());
        }
    }

    /// @return True when the future holds a value or an exception, without blocking.
    template <typename T>
    static bool isReady(const std::shared_future<T> &future) {
        return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    }

    /// Forget the current goal so no later tick or halt acts on it.
    void clearGoal() {
        goal_context_.reset();
        goal_future_.reset();
        result_future_.reset();
    }

    std::string label_;
    rclcpp::Node::SharedPtr node_;
    typename rclcpp_action::Client<ActionT>::SharedPtr action_client_;
    std::shared_ptr<GoalContext> goal_context_;
    std::optional<std::shared_future<typename GoalHandle::SharedPtr>> goal_future_;
    std::optional<std::shared_future<typename GoalHandle::WrappedResult>> result_future_;
};

}  // namespace micipsa_behavior

#endif  // MICIPSA_BEHAVIOR_ACTION_ACTION_CLIENT_NODE_H
