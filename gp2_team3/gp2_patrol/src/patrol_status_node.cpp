/**
 * @file operator_node.cpp
 * @author Jacob Collier-Tenison (jacobct@umd.edu)
 * @brief Defines the functions of patrol_status_node.hpp
 * 
 */
#include "gp2_patrol/patrol_status_node.hpp"

namespace gp2_patrol {

void PatrolStatusNode::publish_status() {
    gp2_interfaces::msg::PatrolStatus status{};
    status.paused = paused_;
    patrol_status_publisher_->publish(status);
}
void PatrolStatusNode::update_status(const gp2_interfaces::msg::PatrolCommand &msg) {
    if (msg.command == gp2_interfaces::msg::PatrolCommand::PAUSE) {
        paused_ = true;
        RCLCPP_INFO_STREAM(get_logger(), "patrol paused");
    }
    else if (msg.command == gp2_interfaces::msg::PatrolCommand::RESUME) {
        paused_ = false;
        RCLCPP_INFO_STREAM(get_logger(), "patrol resumed");
    }
}

} // namespace gp2_patrol