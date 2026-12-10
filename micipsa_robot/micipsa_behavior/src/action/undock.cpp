#include "micipsa_behavior/action/undock.h"

namespace micipsa_behavior {

UnDock::UnDock(const std::string &name, const BT::NodeConfig &config)
    : ActionClientNode(name, config, "/undock_robot", "UnDock") {}

BT::PortsList UnDock::providedPorts() {
    return {};
}

std::optional<UnDock::Goal> UnDock::createGoal() {
    std::string dock_type;

    if (!config().blackboard->get("selected_dock_type", dock_type)) {
        RCLCPP_ERROR(node()->get_logger(), "No dock type selected");
        return std::nullopt;
    }

    Goal goal;
    goal.dock_type = dock_type;
    return goal;
}

}  // namespace micipsa_behavior
