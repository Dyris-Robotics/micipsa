#ifndef MICIPSA_BEHAVIOR_ACTION_UNDOCK_H
#define MICIPSA_BEHAVIOR_ACTION_UNDOCK_H

#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/undock_robot.hpp>

#include "behaviortree_cpp/bt_factory.h"
#include "micipsa_behavior/action/action_client_node.h"

namespace micipsa_behavior {

/// Undocks the robot from a dock of the type named by the blackboard key
/// "selected_dock_type", through the /undock_robot action server.
class UnDock : public ActionClientNode<nav2_msgs::action::UndockRobot> {
   public:
    UnDock(const std::string &name, const BT::NodeConfig &config);

    static BT::PortsList providedPorts();

   private:
    std::optional<Goal> createGoal() override;
};

}  // namespace micipsa_behavior

#endif  // MICIPSA_BEHAVIOR_ACTION_UNDOCK_H
