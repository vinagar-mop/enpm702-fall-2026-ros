/**
 * @file controller_node.cpp
 * @author Andrew Schug (aschug@umd.edu)
 * @brief Implements the proportional controller for checkpoint navigation, velocity commands,
 * feedback publishing, and lidar detection of obstacles.
 * @version 0.1
 * @date 2026-12-04
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#include "gp2_patrol/controller_node.hpp"
#include "gp2_patrol/geometry.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>

namespace gp2_patrol {

void ControllerNode::odometry_callback(const nav_msgs::msg::Odometry &msg){
    current_x_ = msg.pose.pose.position.x;
    current_y_ = msg.pose.pose.position.y;
    current_yaw_ = yaw_from_quaternion(msg.pose.pose.orientation);
    has_odometry_ = true;
}

void ControllerNode::publish_command(double linear, double angular) {

    // Use TwistStamped for the Gazebo ROSbot and Twist for the stand-in robot.
    if (use_stamped_cmd_vel_) {
        geometry_msgs::msg::TwistStamped cmd{};

        cmd.header.stamp = now();
        cmd.header.frame_id = "base_link";
        cmd.twist.linear.x = linear;
        cmd.twist.angular.z = angular;

        stamped_command_publisher_->publish(cmd);

    } else {
        geometry_msgs::msg::Twist cmd{};

        cmd.linear.x = linear;
        cmd.angular.z = angular;

        command_publisher_->publish(cmd);
    }
}


void ControllerNode::publish_result(uint8_t outcome) {
    gp2_interfaces::msg::CheckpointResult result{};
    result.header.stamp = now();
    result.checkpoint_id = current_goal_id_;
    result.outcome = outcome;
    if (has_odometry_) {
        result.final_distance_m = distance_between(current_x_, current_y_, goal_x_, goal_y_);
    } else {
        result.final_distance_m = 0.0;
    }
    result_publisher_->publish(result);
}

void ControllerNode::finish_goal(uint8_t outcome) {
    if (!goal_active_) {
        return;
    }
    // Stop the robot and publish the outcome of the checkpoint.
    publish_command(0.0, 0.0);
    publish_result(outcome);

    // Reset the navigation state
    goal_active_ = false;
    goal_timer_started_ = false;
}

void ControllerNode::goal_callback(const gp2_interfaces::msg::CheckpointGoal &msg) {
    // Cancel any currently active goal
    if (goal_active_) {
        finish_goal(gp2_interfaces::msg::CheckpointResult::OUTCOME_CANCELLED);
    }

    // Find the requested checkpoint ID
    const auto it{std::find(checkpoint_ids_.begin(), checkpoint_ids_.end(), msg.checkpoint_id)};

    // Reject an invalid checkpoint
    if (it == checkpoint_ids_.end()) {
        gp2_interfaces::msg::CheckpointResult result{};
        result.header.stamp = now();
        result.checkpoint_id = msg.checkpoint_id;
        result.outcome = gp2_interfaces::msg::CheckpointResult::OUTCOME_REJECTED;
        result_publisher_->publish(result);
        RCLCPP_WARN(get_logger(), "Checkpoint %u is invalid", msg.checkpoint_id);
        return;
    }

    // Determine the checkpoint's index in the parameter arrays
    const auto index{static_cast<std::size_t>(std::distance(checkpoint_ids_.begin(), it))};

    // Check to make sure checkpoint paramaters are complete
    if (index >= checkpoint_x_.size() || index >= checkpoint_y_.size() || index >= checkpoint_heading_.size()) {
        gp2_interfaces::msg::CheckpointResult result{};
        result.header.stamp = now();
        result.checkpoint_id = msg.checkpoint_id;
        result.outcome = gp2_interfaces::msg::CheckpointResult::OUTCOME_REJECTED;
        result_publisher_->publish(result);
        RCLCPP_WARN(get_logger(), "Checkpoint parameters are incomplete");
        return;
    }

    // Store goal pose
    current_goal_id_ = msg.checkpoint_id;
    goal_x_ = checkpoint_x_[index];
    goal_y_ = checkpoint_y_[index];
    goal_heading_ = checkpoint_heading_[index];

    // Activate navigation
    goal_active_ = true;
    goal_timer_started_ = false;

    RCLCPP_INFO(get_logger(), "Navigating to checkpoint %u: x=%.2f, y=%.2f, heading=%.2f", 
                            current_goal_id_, goal_x_, goal_y_, goal_heading_);
}

void ControllerNode::control_callback(){
    if (!goal_active_ || !has_odometry_){
        return;
    }

    // Stop naviagtion if an obstacle is deteced within stopping distance
    if (has_valid_front_range_ && latest_front_range_ < stop_range_m_) {
        finish_goal(gp2_interfaces::msg::CheckpointResult::OUTCOME_OBSTACLE);
        return;
    }

    // Start goal timer once navigation begins with odometry
    if (!goal_timer_started_) {
        goal_start_time_ = now();
        goal_timer_started_ = true;
    }

     // Check if the goal has timed out
    const double elapsed{(now() - goal_start_time_).seconds()};
    if (elapsed > goal_timeout_s_) {
        finish_goal(gp2_interfaces::msg::CheckpointResult::OUTCOME_TIMED_OUT);
        return;
    }

    // Calculate the distance and heading error to the checkpoint
    const double distance{distance_between(current_x_, current_y_, goal_x_, goal_y_)};
    const double target_bearing{bearing_between(current_x_, current_y_, goal_x_, goal_y_)};
    const double heading_error{angle_difference(target_bearing, current_yaw_)};

    if (distance <= distance_tolerance_m_) {
        const double final_heading_error{angle_difference(goal_heading_, current_yaw_)};

        if (std::abs(final_heading_error) <= yaw_tolerance_rad_) {
            finish_goal(gp2_interfaces::msg::CheckpointResult::OUTCOME_REACHED);
            return;
        }

        // Rotate in place to match the checkpoints final heading
        const double angular_velocity{std::clamp(kp_angular_ * final_heading_error, -max_angular_rps_, max_angular_rps_)};
        publish_command(0.0, angular_velocity);
        return;
    }

    // Proportional control, limits max turning speed
    const double angular_velocity{std::clamp(kp_angular_ * heading_error, -max_angular_rps_, max_angular_rps_)};

    // Proportional linear control, reduces forward speed when heading error is too large
    const double linear_velocity{std::min(kp_linear_ * distance, max_linear_mps_) * std::max(0.0, std::cos(heading_error))};

    publish_command(linear_velocity, angular_velocity);
}

void ControllerNode::feedback_callback() {

    // Publish feedback only when a goal is active and has odometry
    if (!goal_active_ || !has_odometry_) {
        return;
    }
    gp2_interfaces::msg::CheckpointFeedback feedback{};
    feedback.header.stamp = now();
    feedback.checkpoint_id = current_goal_id_;
    feedback.distance_left_m = distance_between(current_x_, current_y_, goal_x_, goal_y_);

    // Calculate the heading error for the current phase
    if (feedback.distance_left_m <= distance_tolerance_m_) {
        feedback.heading_error_rad = angle_difference(goal_heading_, current_yaw_);
    } else {
        const double target_bearing{bearing_between(current_x_, current_y_, goal_x_, goal_y_)};
        feedback.heading_error_rad = angle_difference(target_bearing, current_yaw_);
    }

    feedback_publisher_->publish(feedback);
}

double ControllerNode::front_range_average(const sensor_msgs::msg::LaserScan &scan) const {

    const double half_angle{cone_half_angle_deg_ * std::numbers::pi / 180.0};
    double range_sum{0.0};
    std::size_t valid_count{0};

    for (std::size_t i{0}; i < scan.ranges.size(); ++i) {
        const double range_m{scan.ranges[i]};

        if (!std::isfinite(range_m) || range_m < scan.range_min || range_m > scan.range_max) {
            continue;
        }
        const double angle_rad{scan.angle_min + static_cast<double>(i) * scan.angle_increment};
        const double angle_error{angle_difference(angle_rad, forward_angle_rad_)};

        if (std::abs(angle_error) > half_angle) {
            continue;
        }
        range_sum += range_m;
        ++valid_count;
    }
    if (valid_count == 0) {
        return std::numeric_limits<double>::infinity();
    }
    return range_sum / static_cast<double>(valid_count);
}

void ControllerNode::scan_callback(const sensor_msgs::msg::LaserScan &msg) {

// Calculate the forward lidar angle from the configured index on the first scan.
    if (!forward_angle_initialized_) {

        // Verify that the configured index is within the scan array.
        if (straight_ahead_index_ < 0 ||
            static_cast<std::size_t>(straight_ahead_index_) >= msg.ranges.size()) {

            RCLCPP_ERROR(get_logger(), "Invalid straight_ahead_index");
            return;
        }

        forward_angle_rad_ =
            msg.angle_min +
            static_cast<double>(straight_ahead_index_) * msg.angle_increment;

        forward_angle_initialized_ = true;

        RCLCPP_INFO(
            get_logger(),
            "Forward lidar angle initialized to %.3f rad",
            forward_angle_rad_);
    }

    const double average_range{front_range_average(msg)};

    if (!std::isfinite(average_range)) {
        has_valid_front_range_ = false;
        return;
    }

    latest_front_range_ = average_range;
    has_valid_front_range_ = true;

    if (goal_active_ && average_range < stop_range_m_) {
        RCLCPP_WARN(get_logger(), "Obstacle detected at %.2f m", average_range);
        finish_goal(gp2_interfaces::msg::CheckpointResult::OUTCOME_OBSTACLE);
    }
}

void ControllerNode::cancel_callback(const std_msgs::msg::Empty &) {
    if (!goal_active_) {
        return;
    }
    RCLCPP_INFO(get_logger(), "Cancelling checkpoint %u", current_goal_id_);
    finish_goal(gp2_interfaces::msg::CheckpointResult::OUTCOME_CANCELLED);
}


}  // namespace gp2_patrol