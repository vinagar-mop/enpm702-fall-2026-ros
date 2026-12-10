/**
 * @file operator_node.hpp
 * @author Jacob Collier-Tenison (jacobct@umd.edu)
 * @brief  Publishes stop and resume commands for the robot.
 */

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <functional>
#include "gp2_interfaces/msg/patrol_command.hpp"

namespace gp2_patrol {

class OperatorNode : public rclcpp::Node {
    public:
        /**
         * @brief Constructs an operator node to resume at 2 seconds, pause at 12 seconds, and resume again at 16 seconds.
         */
        OperatorNode()
            : rclcpp::Node{"operator_node"},
            publish_operation_(create_publisher<gp2_interfaces::msg::PatrolCommand>("patrol_command", 10)),
            initial_resume_timer_{create_timer(std::chrono::seconds{30},
                                            std::bind(&OperatorNode::initial_resume_timer_callback_, this))},
            pause_timer_{create_timer(std::chrono::seconds{40},
                                            std::bind(&OperatorNode::pause_timer_callback_, this))},
            resume_timer_{create_timer(std::chrono::seconds{50},
                                            std::bind(&OperatorNode::resume_timer_callback_, this))} {}
    private:
        rclcpp::Publisher<gp2_interfaces::msg::PatrolCommand>::SharedPtr publish_operation_; // Publisher to patrol_command topic
        rclcpp::TimerBase::SharedPtr initial_resume_timer_; // Timer to resume after two seconds
        rclcpp::TimerBase::SharedPtr pause_timer_; // Timer to pause after 12 seconds
        rclcpp::TimerBase::SharedPtr resume_timer_; // Timer to resume after 16 seconds
        /**
         * @brief Sends a resume command, logs, and deletes timer
         * 
         */
        void initial_resume_timer_callback_();
        /**
         * @brief Sends a pause command, logs, and deletes timer
         * 
         */
        void pause_timer_callback_();
        /**
         * @brief Sends a resume command, logs, and deleter timer
         * 
         */
        void resume_timer_callback_();
        /**
         * @brief Helper function to publish a resume command
         * 
         */
        void publish_resume_();
    };

} // namespace gp2_patrol