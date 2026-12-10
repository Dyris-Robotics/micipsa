#ifndef MICIPSA_BEHAVIOR_ACTION_DOCK_H
#define MICIPSA_BEHAVIOR_ACTION_DOCK_H

#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/dock_robot.hpp>

#include "behaviortree_cpp/bt_factory.h"
#include "micipsa_behavior/action/action_client_node.h"

namespace micipsa_behavior {

/// Docks the robot at the dock named by the blackboard key "selected_dock", through the
/// /dock_robot action server.
class Dock : public ActionClientNode<nav2_msgs::action::DockRobot> {
   public:
    Dock(const std::string &name, const BT::NodeConfig &config);

    static BT::PortsList providedPorts();

   private:
    std::optional<Goal> createGoal() override;
    GoalHandle::FeedbackCallback createFeedbackCallback() const override;
};

}  // namespace micipsa_behavior

#endif  // MICIPSA_BEHAVIOR_ACTION_DOCK_H
