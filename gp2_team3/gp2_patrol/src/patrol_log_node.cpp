/**
 * @file patrol_log_node.cpp
 * @author Jacob Collier-Tenison (jacobct@umd.edu)
 * @brief Definitions of functions from patrol_log_node.hpp
 * 
 */
#include "gp2_patrol/patrol_log_node.hpp"

#include <cmath>
#include <chrono>
#include <thread>

namespace gp2_patrol {


void PatrolLogNode::update_counts(const gp2_interfaces::msg::InspectionReport &msg) {
    if (msg.result == gp2_interfaces::msg::InspectionReport::RESULT_CLEAR) {
        clear_count_++;
    } else if (msg.result == gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED) {
        blocked_count_++;
    } else if (msg.result == gp2_interfaces::msg::InspectionReport::RESULT_DOOR_OPEN) {
        door_open_count_++;
    } else if (msg.result == gp2_interfaces::msg::InspectionReport::RESULT_DOOR_CLOSED) {
        door_closed_count_++;
    }
}
void PatrolLogNode::generate_log() {
    work_timer_->reset();
}

void PatrolLogNode::log() {
    RCLCPP_INFO_STREAM(get_logger(), "patrol log: clear " << clear_count_ << ", blocked " << blocked_count_ << ", door open " << door_open_count_ << ", door closed " << door_closed_count_);
    work_timer_->cancel();
}

} // namespace gp2_patrol
