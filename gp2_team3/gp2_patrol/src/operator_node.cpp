/**
 * @file operator_node.cpp
 * @author Jacob Collier-Tenison (jacobct@umd.edu)
 * @brief Defines the functions of operator_node.hpp
 * 
 */
#include <gp2_patrol/operator_node.hpp>

namespace gp2_patrol {

void OperatorNode::initial_resume_timer_callback_() {
    publish_resume_();
    this->initial_resume_timer_->cancel();
}

void OperatorNode::pause_timer_callback_() {
    gp2_interfaces::msg::PatrolCommand msg{};
    msg.command = gp2_interfaces::msg::PatrolCommand::PAUSE;
    msg.header.stamp = this->now();
    msg.reason  = "operator pause";
    publish_operation_->publish(msg);
    RCLCPP_INFO_STREAM(get_logger(),"sent PAUSE (operator pause)");
    this->pause_timer_->cancel();
}

void OperatorNode::resume_timer_callback_() {
    publish_resume_();
    this->resume_timer_->cancel();
}

void OperatorNode::publish_resume_() {
    gp2_interfaces::msg::PatrolCommand msg{};
    msg.command = gp2_interfaces::msg::PatrolCommand::RESUME;
    msg.header.stamp = this->now();
    msg.reason  = "operator resume";
    publish_operation_->publish(msg);
    RCLCPP_INFO_STREAM(get_logger(),"sent RESUME (operator resume)");
}

} // namespace gp2_patrol
