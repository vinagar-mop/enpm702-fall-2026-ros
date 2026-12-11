/**
 * @file mission_node.hpp
 * @author Vinay Agarwal (vinagar1@umd.edu)
 * @brief   The mission node would publish goals on 1 and 2 when the goal is needed
 * @version 0.1
 * @date 2026-11-18
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#pragma once

#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <ros_gz_interfaces/msg/logical_camera_image.hpp>
#include <gp2_interfaces/msg/checkpoint_goal.hpp>
#include <gp2_interfaces/msg/checkpoint_result.hpp>
#include <gp2_interfaces/msg/patrol_status.hpp>
#include <gp2_interfaces/msg/inspection_report.hpp>

#include <std_msgs/msg/empty.hpp>

#include "tf2/exceptions.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_ros/buffer.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"


/**
 * @brief Mission class reports any and every message that arrives. This class also keeps the last scan.
 * 
 */

 namespace gp2_patrol {

// The reference solution uses 1.55 m as the doorway_distance_m of both doors, 
// 0.4 m as door_tolerance_m, and 
// 1.0 m as blocked_range_m.

class MissionNode : public rclcpp::Node {
    public:
    /**
     * @brief constructor for the mission set all and every node to there default value
     * 
     */
        MissionNode()
            : rclcpp::Node{"mission_node"},
            subscriber_scan_{this->create_subscription<sensor_msgs::msg::LaserScan>("scan", 10, std::bind(&MissionNode::subscriber_scan_callback, this, std::placeholders::_1))},
            subscriber_patrol_status_{this->create_subscription<gp2_interfaces::msg::PatrolStatus>("patrol_status", 10, std::bind(&MissionNode::subscriber_patrol_status_callback, this, std::placeholders::_1))},
            subscriber_checkoutpoint_result_{this->create_subscription<gp2_interfaces::msg::CheckpointResult>("checkpoint_result", 10, std::bind(&MissionNode::subscriber_checkoutpoint_result_callback, this, std::placeholders::_1))},
            subscriber_logical_camera_image_{this->create_subscription<ros_gz_interfaces::msg::LogicalCameraImage>("logical_camera", 10, std::bind(&MissionNode::subscriber_logical_camera_image_callback, this, std::placeholders::_1))},

            publisher_inspect_{this->create_publisher<gp2_interfaces::msg::InspectionReport>("inspection_report", 10)},
            publisher_checkpoint_goal_{this->create_publisher<gp2_interfaces::msg::CheckpointGoal>("checkpoint_goal",10)},
            publisher_cancel_{this->create_publisher<std_msgs::msg::Empty>("cancel_goal",10)}
            {            
                this->declare_parameter<double>("door_tolerance_m", 0.4);
                door_tolerance_m_ = this->get_parameter("door_tolerance_m").as_double();

                this->declare_parameter<double>("blocked_range_m", 1.0);
                blocked_range_m_ = this->get_parameter("blocked_range_m").as_double();
                
                this->declare_parameter<double>("cone_half_angle_deg", 10.0);
                cone_half_angle_deg_ = this->get_parameter("cone_half_angle_deg").as_double();

                this->declare_parameter<int64_t>("straight_ahead_index", 0);
                straight_ahead_index_ = this->get_parameter("straight_ahead_index").as_int();

                this->declare_parameter<std::vector<int64_t>>("checkpoint_ids", std::vector<int64_t>{});
                checkpoint_ids_ = this->get_parameter("checkpoint_ids").as_integer_array();
                
                this->declare_parameter<std::vector<int64_t>>("kind", std::vector<int64_t>{});
                kind_ = this->get_parameter("kind").as_integer_array();

                this->declare_parameter<std::vector<double>>("doorway_distance_m", std::vector<double>{});
                doorway_distance_m_ = this->get_parameter("doorway_distance_m").as_double_array();
               // setting up target frame buffers for cameras
                tf_buffer_  = std::make_unique<tf2_ros::Buffer>(this->get_clock());
                tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
            }

    private:
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscriber_scan_;
        rclcpp::Subscription<gp2_interfaces::msg::PatrolStatus>::SharedPtr subscriber_patrol_status_;
        rclcpp::Subscription<gp2_interfaces::msg::CheckpointResult>::SharedPtr subscriber_checkoutpoint_result_;
        rclcpp::Subscription<ros_gz_interfaces::msg::LogicalCameraImage>::SharedPtr subscriber_logical_camera_image_;

        rclcpp::Publisher<gp2_interfaces::msg::InspectionReport>::SharedPtr publisher_inspect_;
        rclcpp::Publisher<gp2_interfaces::msg::CheckpointGoal>::SharedPtr publisher_checkpoint_goal_;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr publisher_cancel_;
        
        void subscriber_scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
        void subscriber_patrol_status_callback(const gp2_interfaces::msg::PatrolStatus::SharedPtr msg);
        void subscriber_checkoutpoint_result_callback(const gp2_interfaces::msg::CheckpointResult::SharedPtr msg);
        void subscriber_logical_camera_image_callback(const ros_gz_interfaces::msg::LogicalCameraImage::SharedPtr msg);

        void send_current_goal();
        double average_of_the_cone_head(const sensor_msgs::msg::LaserScan &scan) const;

    
        sensor_msgs::msg::LaserScan::SharedPtr last_scan_;                  // points to the last scan befor new frame
        ros_gz_interfaces::msg::LogicalCameraImage::SharedPtr last_image_; // points to the last image before a new frame

        uint32_t current_checkpoint_id_{0};                // How many goals we've published so far and that is current checkpoint ID
        double door_tolerance_m_{0.4};                     // default parameter for tolerance m.
        float blocked_range_m_{1.0};                       // default value to the range block
        double cone_half_angle_deg_{10.0};                 // cone half angle added
        int64_t straight_ahead_index_{0};                  // straight ahead angle
        
        std::vector<int64_t> checkpoint_ids_{0};           // default parameters for the checkpoint ID
        std::vector<int64_t> kind_{0};                     // kind parameter for kind
        std::vector<double> doorway_distance_m_{0.0};      // doorway_distance data.

        bool paused_{true};                                // the patrol starts paused (spec)

        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};

        double freshness_limit_s_{1.30}; // refresh limit for the time period

    };      
 
 }
