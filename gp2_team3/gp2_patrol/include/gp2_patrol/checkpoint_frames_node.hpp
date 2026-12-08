#pragma once

#include <rclcpp/rclcpp.hpp>
#include <vector>
#include <tf2_ros/static_transform_broadcaster.h>

namespace gp2_patrol {

class CheckpointFramesNode : public rclcpp::Node {
    public:
        CheckpointFramesNode() : rclcpp::Node{"checkpoint_frames_node"}, static_broadcaster_{this} {
            // Checkpoint parameters
            declare_parameter("checkpoint_ids", std::vector<int64_t>{1, 2, 3, 4});
            declare_parameter("x", std::vector<double>{2.0, 2.0, 0.0, 0.0});
            declare_parameter("y", std::vector<double>{0.0, 2.0, 2.0, 4.0});
            declare_parameter("heading", std::vector<double>{0.0, 0.0, 0.0, 0.0});

            checkpoint_ids_ = get_parameter("checkpoint_ids").as_integer_array();
            checkpoint_x_ = get_parameter("x").as_double_array();
            checkpoint_y_ = get_parameter("y").as_double_array();
            checkpoint_heading_ = get_parameter("heading").as_double_array();
            broadcast_frames();
        }
    private:
        void broadcast_frames();
        std::vector<int64_t> checkpoint_ids_;    // Vector of each checkpoint's identifier
        std::vector<double> checkpoint_x_;       // Vector of each checkpoint's x position in meters
        std::vector<double> checkpoint_y_;       // Vector of each checkpoint's y position in meters
        std::vector<double> checkpoint_heading_; // Vector of heading of each checkpoint in radians
        tf2_ros::StaticTransformBroadcaster static_broadcaster_;  // Broadcaster to publish the static transform of each checkpoint

};

} // namespace gp2_patrol