#include "micipsa_behavior/action/select_dock.h"

namespace micipsa_behavior {

namespace {

// One budget for both waiting for the service and waiting for its answer.
constexpr std::chrono::seconds REQUEST_TIMEOUT_S{2};

}  // namespace

SelectDock::SelectDock(const std::string &name, const BT::NodeConfig &config)
    : BT::StatefulActionNode(name, config) {
    node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");

    if (!node_) {
        throw std::runtime_error("Failed to get ROS2 node from blackboard");
    }

    client_ = node_->create_client<SetParameters>("/dock_pose_node/set_parameters");

    RCLCPP_INFO(node_->get_logger(), "SelectDock /dock_pose_node/set_parameters client created");
}

BT::PortsList SelectDock::providedPorts() {
    return {BT::InputPort<std::string>("dock"), BT::InputPort<std::string>("dock_type")};
}

BT::NodeStatus SelectDock::onStart() {
    auto dock = getInput<std::string>("dock");
    auto dock_type = getInput<std::string>("dock_type");
    if (!dock) {
        RCLCPP_ERROR(node_->get_logger(), "No dock provided");
        return BT::NodeStatus::FAILURE;
    }
    if (!dock_type) {
        RCLCPP_ERROR(node_->get_logger(), "No dock type provided");
        return BT::NodeStatus::FAILURE;
    }

    dock_ = *dock;
    dock_type_ = *dock_type;
    deadline_ = std::chrono::steady_clock::now() + REQUEST_TIMEOUT_S;
    sendRequestIfReady();
    return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SelectDock::onRunning() {
    if (pending_request_ &&
        pending_request_->future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        const auto response = pending_request_->future.get();
        pending_request_.reset();

        if (response->results.size() != 1 || !response->results[0].successful) {
            const std::string reason = response->results.empty() ? "no result returned"
                                                                 : response->results[0].reason;
            RCLCPP_ERROR(node_->get_logger(),
                         "/dock_pose_node rejected dock_frame '%s': %s",
                         dock_.c_str(),
                         reason.c_str());
            return BT::NodeStatus::FAILURE;
        }

        config().blackboard->set("selected_dock", dock_);
        config().blackboard->set("selected_dock_type", dock_type_);
        RCLCPP_INFO(node_->get_logger(), "Selected dock '%s'", dock_.c_str());
        return BT::NodeStatus::SUCCESS;
    }

    if (std::chrono::steady_clock::now() >= deadline_) {
        dropPendingRequest();
        RCLCPP_ERROR(node_->get_logger(),
                     "/dock_pose_node/set_parameters did not answer within 2 s, SelectDock fails "
                     "for dock '%s'",
                     dock_.c_str());
        return BT::NodeStatus::FAILURE;
    }

    sendRequestIfReady();
    return BT::NodeStatus::RUNNING;
}

void SelectDock::onHalted() {
    dropPendingRequest();
    RCLCPP_WARN(node_->get_logger(),
                "SelectDock halted, dropping pending dock_frame request for '%s'",
                dock_.c_str());
}

void SelectDock::sendRequestIfReady() {
    if (pending_request_ || !client_->service_is_ready()) {
        return;
    }

    auto request = std::make_shared<SetParameters::Request>();
    request->parameters.push_back(rclcpp::Parameter("dock_frame", dock_).to_parameter_msg());
    pending_request_.emplace(client_->async_send_request(request));
}

void SelectDock::dropPendingRequest() {
    if (pending_request_) {
        client_->remove_pending_request(pending_request_->request_id);
        pending_request_.reset();
    }
}

}  // namespace micipsa_behavior
