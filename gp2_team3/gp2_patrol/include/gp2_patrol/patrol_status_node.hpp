/**
 * @file patrol_status_node.hpp
 * @author Jacob Collier-Tenison (jacobct@umd.edu)
 * @brief A node to monitor the patrol command topic to continously publish the patrol status 
 * 
 */
#pragma once
#include <functional>
#include <rclcpp/rclcpp.hpp>
#include <gp2_interfaces/msg/patrol_command.hpp>
#include <gp2_interfaces/msg/patrol_status.hpp>

namespace gp2_patrol {

class PatrolStatusNode : public rclcpp::Node {
    /**
     * @brief Creates a patrol status node to subscribe to patrol_command and publish current status at 2 hz
     * 
     */
    public:
        PatrolStatusNode() 
            : rclcpp::Node{"patrol_status_node"}, 
            patrol_status_timer_{create_timer(std::chrono::milliseconds{500}, std::bind(&PatrolStatusNode::publish_status, this))},
            patrol_status_publisher_{create_publisher<gp2_interfaces::msg::PatrolStatus>("patrol_status", 10)},
            patrol_cmd_subscriber_{create_subscription<gp2_interfaces::msg::PatrolCommand>("patrol_command", 10, std::bind(&PatrolStatusNode::update_status, this, std::placeholders::_1))}
            {}
    private:
        /**
         * @brief Publishes the current patrol status to patrol_status
         * 
         */
        void publish_status();
        /**
         * @brief Updates the patrol status from a patrol command
         * 
         * @param msg The patrol command
         */
        void update_status(const gp2_interfaces::msg::PatrolCommand &msg);
        bool paused_{true}; // The current patrol status (true if paused, false otherwise)
        rclcpp::TimerBase::SharedPtr patrol_status_timer_; // A timer to publish the patrol status
        rclcpp::Publisher<gp2_interfaces::msg::PatrolStatus>::SharedPtr patrol_status_publisher_; // A publisher to publish to patrol_status
        rclcpp::Subscription<gp2_interfaces::msg::PatrolCommand>::SharedPtr patrol_cmd_subscriber_; // A subscriber to patrol_command to update status
};

} // namespace gp2_patrol