#ifndef MICIPSA_BEHAVIOR_ACTION_SPIN_H
#define MICIPSA_BEHAVIOR_ACTION_SPIN_H

#include <math.h>

#include <memory>
#include <optional>
#include <string>

#include <nav2_msgs/action/spin.hpp>

#include "behaviortree_cpp/bt_factory.h"
#include "micipsa_behavior/action/action_client_node.h"

namespace micipsa_behavior {

/// Spins the robot in place by the input port "angle", in radians, through the /spin action
/// server.
class Spin : public ActionClientNode<nav2_msgs::action::Spin> {
   public:
    Spin(const std::string &name, const BT::NodeConfig &config);

    static BT::PortsList providedPorts();

   private:
    std::optional<Goal> createGoal() override;
    GoalHandle::FeedbackCallback createFeedbackCallback() const override;
};

}  // namespace micipsa_behavior

#endif  // MICIPSA_BEHAVIOR_ACTION_SPIN_H
