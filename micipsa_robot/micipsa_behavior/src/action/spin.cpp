#include "micipsa_behavior/action/spin.h"

namespace micipsa_behavior {

Spin::Spin(const std::string &name, const BT::NodeConfig &config)
    : ActionClientNode(name, config, "/spin", "Spin") {}

BT::PortsList Spin::providedPorts() {
    return {BT::InputPort<float>("angle")};
}

std::optional<Spin::Goal> Spin::createGoal() {
    auto angle = getInput<float>("angle");

    if (!angle) {
        RCLCPP_ERROR(node()->get_logger(), "Missing input port [angle]");
        return std::nullopt;
    }

    Goal goal;
    goal.target_yaw = *angle;
    return goal;
}

Spin::GoalHandle::FeedbackCallback Spin::createFeedbackCallback() const {
    // Runs on the executor thread, so it captures copies and never this.
    return
        [logger = node()->get_logger(),
         clock = node()->get_clock()](GoalHandle::SharedPtr /*goal_handle*/,
                                      const std::shared_ptr<const nav2_msgs::action::Spin::Feedback>
                                          feedback) {
            RCLCPP_DEBUG_THROTTLE(logger,
                                  *clock,
                                  1000,
                                  "Angular distance traveled: %.2f",
                                  feedback->angular_distance_traveled);
        };
}

}  // namespace micipsa_behavior
