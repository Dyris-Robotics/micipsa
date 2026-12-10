#ifndef MICIPSA_BEHAVIOR_ACTION_SELECT_DOCK_H
#define MICIPSA_BEHAVIOR_ACTION_SELECT_DOCK_H

#include <chrono>
#include <optional>
#include <string>

#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/bt_factory.h"

namespace micipsa_behavior {

/// Select the dock to use by setting the dock_frame parameter of /dock_pose_node.
///
/// Ticks never block. The request is sent once /dock_pose_node/set_parameters is ready,
/// and the node fails if the service is missing or has not answered within 2 s of the
/// start. On success it writes selected_dock and selected_dock_type to the blackboard.
/// All state is touched only on the tick thread, the ROS node spins on another thread.
class SelectDock : public BT::StatefulActionNode {
   public:
    /// Create the node and its /dock_pose_node/set_parameters client.
    ///
    /// @throws std::runtime_error If the blackboard holds no "node" entry.
    SelectDock(const std::string &name, const BT::NodeConfig &config);

    /// Input ports dock (dock frame to select) and dock_type (stored with it).
    static BT::PortsList providedPorts();

    /// Read the ports, start the 2 s budget and send the request if the service is ready.
    ///
    /// @return FAILURE if a port is missing, RUNNING otherwise.
    BT::NodeStatus onStart() override;

    /// Check the request without blocking.
    ///
    /// @return SUCCESS when the dock is accepted, FAILURE when it is rejected or the 2 s
    /// budget has passed, RUNNING otherwise.
    BT::NodeStatus onRunning() override;

    /// Drop the pending request, so a late answer writes nothing to the blackboard.
    void onHalted() override;

   private:
    using SetParameters = rcl_interfaces::srv::SetParameters;

    void sendRequestIfReady();
    void dropPendingRequest();

    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<SetParameters>::SharedPtr client_;
    std::string dock_;
    std::string dock_type_;
    std::chrono::steady_clock::time_point deadline_;
    std::optional<rclcpp::Client<SetParameters>::FutureAndRequestId> pending_request_;
};

}  // namespace micipsa_behavior

#endif  // MICIPSA_BEHAVIOR_ACTION_SELECT_DOCK_H
