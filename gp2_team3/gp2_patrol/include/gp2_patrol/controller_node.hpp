/**
 * @file controller_node.hpp
 * @author Andrew Schug (aschug@umd.edu)
 * @brief Declarations for all the subscribers, publishers, timers, and parameters for
 * the navigation controller node. 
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

    /**
     * @brief Constructs the controller node and intializes the ROS interfaces. Creates subscriptions, publishers,
     * and timers. Declares and gets checkpoint, controller, obstacle detection, and timeout parameters.
     * The velocity type is selected based on the use_stamped_cmd_vel parameter to use stamped twist or just twist 
     * whether using ROSbot or stand-in robot.
     * 
     */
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

        // Proportional controller parameters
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
        declare_parameter("straight_ahead_index", 1);
        declare_parameter("goal_timeout_s", 90.0);

        stop_range_m_ = get_parameter("stop_range_m").as_double();
        cone_half_angle_deg_ = get_parameter("cone_half_angle_deg").as_double();
        straight_ahead_index_ = get_parameter("straight_ahead_index").as_int();
        goal_timeout_s_ = get_parameter("goal_timeout_s").as_double();

        // Selecting the velocity command based on the robot being used
        if (use_stamped_cmd_vel_) {
            stamped_command_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
        } else {
            command_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        }
    }

private:

    /**
     * @brief Receives a checkpoint goal and intializes navigation
     * 
     * @param msg The checkpoint goal
     */
    void goal_callback(const gp2_interfaces::msg::CheckpointGoal &msg);

    /**
     * @brief Updates the robot current position and heading
     * 
     * @param msg Odometry message containing robot pose
     */
    void odometry_callback(const nav_msgs::msg::Odometry &msg);

    /**
     * @brief Processes lidar measurements and checks for obstacles
     * 
     * @param msg LaserScan message containing ranges
     */
    void scan_callback(const sensor_msgs::msg::LaserScan &msg);

    /**
     * @brief Cancels the current checkpoint goal
     * 
     * @param msg Empty cancellation request
     */
    void cancel_callback(const std_msgs::msg::Empty &msg);

    /**
     * @brief Executes the proportional navigation controller at 20Hz. 
     * Calculates distance and heading errors to checkpoint, commands
     * linear and angular velocities, does final alignment, and checks for completion,
     * timeout, and obstacles.
     * 
     */
    void control_callback();

    /**
     * @brief Publishes navigation checkpoint info (remaining distance and heading error) at 2Hz
     * 
     */
    void feedback_callback();

    
    /**
     * @brief Publishes linear and angular velocity commands
     * Uses Twist for stand-in robot and TwistStamped for the ROSbot
     * 
     * @param linear Forward velocity in m/s
     * @param angular Angular velocity about the z axis in rad/s
     */
    void publish_command(double linear, double angular);
    
    /**
     * @brief Publishes the result of the current checkpoint goal
     * 
     * @param outcome CheckpointResult outcome saying success, obstacle, cancellation, or timeout
     */
    void publish_result(uint8_t outcome);

    /**
     * @brief Publishes a zero velocity command and the checkpoint result, then it clears
     * the current goal and the timer.
     * 
     * @param outcome CheckpointResult constant
     */
    void finish_goal(uint8_t outcome);

    /**
     * @brief Calculates the average lidar range in the forward cone.
     * Selects the valid meausrements within the cone, returns infinity when nothing is available
     * 
     * @param scan LaserScan message containing lidar measurements
     * @return Avergae forward range in meters
     */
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

    // Pose from odometry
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
    int64_t straight_ahead_index_{1};
    double forward_angle_rad_{0.0};
    bool forward_angle_initialized_{false};
    double goal_timeout_s_{90.0};
    double latest_front_range_{0.0};
    bool has_valid_front_range_{false};
};

}  // namespace gp2_patrol