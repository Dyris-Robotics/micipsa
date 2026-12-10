#include "micipsa_behavior/action/dock.h"

namespace micipsa_behavior {

Dock::Dock(const std::string &name, const BT::NodeConfig &config)
    : ActionClientNode(name, config, "/dock_robot", "Dock") {}

BT::PortsList Dock::providedPorts() {
    return {};
}

std::optional<Dock::Goal> Dock::createGoal() {
    std::string dock_id;

    if (!config().blackboard->get("selected_dock", dock_id)) {
        RCLCPP_ERROR(node()->get_logger(), "No dock selected");
        return std::nullopt;
    }

    Goal goal;
    goal.dock_id = dock_id;
    return goal;
}

Dock::GoalHandle::FeedbackCallback Dock::createFeedbackCallback() const {
    // Runs on the executor thread, so it captures copies and never this.
    return
        [logger = node()->get_logger(),
         clock = node()->get_clock()](GoalHandle::SharedPtr /*goal_handle*/,
                                      const std::shared_ptr<
                                          const nav2_msgs::action::DockRobot::Feedback> feedback) {
            RCLCPP_DEBUG_THROTTLE(logger,
                                  *clock,
                                  2000,
                                  "Docking in progress | state=%u | retries=%u",
                                  feedback->state,
                                  feedback->num_retries);
        };
}

}  // namespace micipsa_behavior
