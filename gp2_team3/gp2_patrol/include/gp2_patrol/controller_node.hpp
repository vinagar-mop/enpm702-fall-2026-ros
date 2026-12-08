/**
 * @file controller_node.hpp
 * @author Andrew Schug (aschug@umd.edu)
 * @brief Declarations for all the subscribers, publishers, timers, and parameters for
 * the controller node.
 * @version 0.1
 * @date 2026-12-04
 * 
 * @copyright Copyright (c) 2026
 * 
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/empty.hpp>

#include <gp2_interfaces/msg/checkpoint_goal.hpp>
#include <gp2_interfaces/msg/checkpoint_feedback.hpp>
#include <gp2_interfaces/msg/checkpoint_result.hpp>

namespace gp2_patrol {

/**
 * @brief Controls the robot to move to the checkpoints using odometry and proportional control
 *  while handling obstacles, cancellations, and timeouts.
 */
class ControllerNode : public rclcpp::Node {
public:
    ControllerNode()
        : rclcpp::Node{"controller_node"},
          goal_subscription_{create_subscription<gp2_interfaces::msg::CheckpointGoal>(
              "checkpoint_goal", 10,
              std::bind(&ControllerNode::goal_callback, this,
                        std::placeholders::_1))},

          odometry_subscription_{create_subscription<nav_msgs::msg::Odometry>(
              "odometry/filtered", 10,
              std::bind(&ControllerNode::odometry_callback, this,
                        std::placeholders::_1))},

          scan_subscription_{create_subscription<sensor_msgs::msg::LaserScan>(
              "scan", 10,
              std::bind(&ControllerNode::scan_callback, this,
                        std::placeholders::_1))},

          cancel_subscription_{create_subscription<std_msgs::msg::Empty>(
              "cancel_goal", 10,
              std::bind(&ControllerNode::cancel_callback, this,
                        std::placeholders::_1))},

          feedback_publisher_{create_publisher<gp2_interfaces::msg::CheckpointFeedback>(
              "checkpoint_feedback", 10)},

          result_publisher_{create_publisher<gp2_interfaces::msg::CheckpointResult>(
              "checkpoint_result", 10)},

          control_timer_{create_wall_timer(
              std::chrono::milliseconds{50},
              std::bind(&ControllerNode::control_callback, this))},

          feedback_timer_{create_wall_timer(
              std::chrono::milliseconds{500},
              std::bind(&ControllerNode::feedback_callback, this))} {

        // Checkpoint parameters
        declare_parameter("checkpoint_ids", std::vector<int64_t>{1, 2, 3, 4});
        declare_parameter("x", std::vector<double>{2.0, 2.0, 0.0, 0.0});
        declare_parameter("y", std::vector<double>{0.0, 2.0, 2.0, 4.0});
        declare_parameter("heading", std::vector<double>{0.0, 0.0, 0.0, 0.0});

        checkpoint_ids_ = get_parameter("checkpoint_ids").as_integer_array();
        checkpoint_x_ = get_parameter("x").as_double_array();
        checkpoint_y_ = get_parameter("y").as_double_array();
        checkpoint_heading_ = get_parameter("heading").as_double_array();

        // Controller parameters
        declare_parameter("kp_linear", 0.8);
        declare_parameter("kp_angular", 1.5);
        declare_parameter("max_linear_mps", 0.5);
        declare_parameter("max_angular_rps", 1.0);
        declare_parameter("distance_tolerance_m", 0.04);
        declare_parameter("yaw_tolerance_rad", 0.025);
        declare_parameter("use_stamped_cmd_vel", false);

        kp_linear_ = get_parameter("kp_linear").as_double();
        kp_angular_ = get_parameter("kp_angular").as_double();
        max_linear_mps_ = get_parameter("max_linear_mps").as_double();
        max_angular_rps_ = get_parameter("max_angular_rps").as_double();
        distance_tolerance_m_ = get_parameter("distance_tolerance_m").as_double();
        yaw_tolerance_rad_ = get_parameter("yaw_tolerance_rad").as_double();
        use_stamped_cmd_vel_ = get_parameter("use_stamped_cmd_vel").as_bool();

        // Obstacle detection and timeout parameters
        declare_parameter("stop_range_m", 0.35);
        declare_parameter("cone_half_angle_deg", 10.0);
        declare_parameter("forward_angle_rad", 0.0);
        declare_parameter("goal_timeout_s", 90.0);

        stop_range_m_ = get_parameter("stop_range_m").as_double();
        cone_half_angle_deg_ = get_parameter("cone_half_angle_deg").as_double();
        forward_angle_rad_ = get_parameter("forward_angle_rad").as_double();
        goal_timeout_s_ = get_parameter("goal_timeout_s").as_double();

        if (use_stamped_cmd_vel_) {
            stamped_command_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
        } else {
            command_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        }
    }

private:
    // Subscriber callbacks
    void goal_callback(const gp2_interfaces::msg::CheckpointGoal &msg);
    void odometry_callback(const nav_msgs::msg::Odometry &msg);
    void scan_callback(const sensor_msgs::msg::LaserScan &msg);
    void cancel_callback(const std_msgs::msg::Empty &msg);

    // Timer callbacks
    void control_callback();
    void feedback_callback();

    // Helper methods
    void publish_command(double linear_speed, double angular_speed);
    void publish_result(uint8_t outcome);
    void finish_goal(uint8_t outcome);
    double front_range_average(const sensor_msgs::msg::LaserScan &scan) const;

    // Subscriptions
    rclcpp::Subscription<gp2_interfaces::msg::CheckpointGoal>::SharedPtr
        goal_subscription_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr
        odometry_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr
        scan_subscription_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr
        cancel_subscription_;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr
        command_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr
        stamped_command_publisher_;
    rclcpp::Publisher<gp2_interfaces::msg::CheckpointFeedback>::SharedPtr
        feedback_publisher_;
    rclcpp::Publisher<gp2_interfaces::msg::CheckpointResult>::SharedPtr
        result_publisher_;

    // Timers
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::TimerBase::SharedPtr feedback_timer_;

    // Pose
    double current_x_{0.0};
    double current_y_{0.0};
    double current_yaw_{0.0};
    bool has_odometry_{false};

    // Checkpoint parameters
    std::vector<int64_t> checkpoint_ids_;
    std::vector<double> checkpoint_x_;
    std::vector<double> checkpoint_y_;
    std::vector<double> checkpoint_heading_;

    // Active goal
    uint32_t current_goal_id_{0};
    double goal_x_{0.0};
    double goal_y_{0.0};
    double goal_heading_{0.0};
    bool goal_active_{false};
    bool goal_timer_started_{false};
    rclcpp::Time goal_start_time_{0, 0, RCL_ROS_TIME};

    // Control parameters
    double kp_linear_{0.8};
    double kp_angular_{1.5};
    double max_linear_mps_{0.5};
    double max_angular_rps_{1.0};
    double distance_tolerance_m_{0.04};
    double yaw_tolerance_rad_{0.025};
    bool use_stamped_cmd_vel_{false};

    // Obstacle detection and timeout
    double stop_range_m_{0.35};
    double cone_half_angle_deg_{10.0};
    double forward_angle_rad_{0.0};
    double goal_timeout_s_{90.0};
    double latest_front_range_{0.0};
    bool has_valid_front_range_{false};
};

}  // namespace gp2_patrol