#include "gp2_patrol/checkpoint_frames_node.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <string>
#include "gp2_patrol/geometry.hpp"

namespace gp2_patrol {
    void CheckpointFramesNode::broadcast_frames() {
        for (std::size_t i{0}; i < checkpoint_ids_.size(); i++) {
            geometry_msgs::msg::TransformStamped transform{};
            transform.header.stamp = now();
            transform.header.frame_id = "odom";
            transform.child_frame_id = "checkpoint_" + std::to_string(checkpoint_ids_.at(i));;
            transform.transform.translation.x = checkpoint_x_.at(i);
            transform.transform.translation.y = checkpoint_y_.at(i);
            transform.transform.rotation = quaternion_from_yaw(checkpoint_heading_.at(i));
            static_broadcaster_.sendTransform(transform);
    }
}

} // namespace gp2_patrol