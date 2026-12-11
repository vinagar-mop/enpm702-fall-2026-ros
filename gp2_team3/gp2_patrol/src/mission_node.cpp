#include "mission/mission_node.hpp"

#include <string>
#include <cmath>
#include <numbers>   
#include <limits>   

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <gp2_interfaces/msg/detected_object.hpp>


void gp2_patrol::MissionNode::send_current_goal()
{
    gp2_interfaces::msg::CheckpointGoal goal{};
    goal.header.stamp = now();
    goal.checkpoint_id = current_checkpoint_id_;      // which id are we on?
    publisher_checkpoint_goal_->publish(goal);        // which publisher?
    RCLCPP_INFO_STREAM(get_logger(), "sent goal " << goal.checkpoint_id);
}


void gp2_patrol::MissionNode::subscriber_scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    this->last_scan_ = msg;
}

void gp2_patrol::MissionNode::subscriber_logical_camera_image_callback(const ros_gz_interfaces::msg::LogicalCameraImage::SharedPtr msg)
{
    this->last_image_ = msg;
}

void gp2_patrol::MissionNode::subscriber_patrol_status_callback(const gp2_interfaces::msg::PatrolStatus::SharedPtr msg)
{
    if (msg->paused) {
        if (paused_) {
            return; // already paused
        }
        paused_ = true;
        publisher_cancel_->publish(std_msgs::msg::Empty{});
        RCLCPP_INFO_STREAM(get_logger(), "paused, cancelled goal "  << current_checkpoint_id_);
    } 
    else {
        if (!paused_) {
            return; // not paused
        }
        paused_ = false;
        if (current_checkpoint_id_ == 0) {           // never started yet
            current_checkpoint_id_ = static_cast<uint32_t>(checkpoint_ids_[0]);   // I need the first column ID
        }
        send_current_goal();                         // start, or resend after pause
    }

}

void gp2_patrol::MissionNode::subscriber_checkoutpoint_result_callback(const gp2_interfaces::msg::CheckpointResult::SharedPtr msg)
{

    if (msg->checkpoint_id != this->current_checkpoint_id_)
    {
        RCLCPP_WARN_STREAM(get_logger(), "Current ID doesn't line up with my ID.");
        return;
    }

    if (msg->outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_CANCELLED)
    {
        return;
    }

    std::size_t index{checkpoint_ids_.size()};             
    for (std::size_t i = 0; i < checkpoint_ids_.size(); i++) {
        if (checkpoint_ids_[i] == msg->checkpoint_id) {                   
            index = i;
            break;
        }
    }
    if (index == checkpoint_ids_.size()) {
        RCLCPP_WARN_STREAM(get_logger(), "checkpoint " << msg->checkpoint_id << " not in params");
        return;
    }

    gp2_interfaces::msg::InspectionReport report{};
    report.header.stamp = now();
    report.checkpoint_id = msg->checkpoint_id;
    bool is_door{kind_[index] == 1};                   
    std::string logged_kind{is_door ? "door" : "room"};
    std::string logged_result{};

    geometry_msgs::msg::PoseStamped current_stamp;

    // assessing the last image.
    if (this->last_image_ == nullptr) {
        RCLCPP_WARN_STREAM(get_logger(), "The last image doesn't exist.");
    }
    else {
        // checking weather the image is fresh enough
        if ((now() - rclcpp::Time(last_image_ ->header.stamp)).seconds() <= freshness_limit_s_) {
            for(const auto & model : this->last_image_->model) {
                if (model.name.rfind("wall",0) == 0 ||
                    model.name.rfind("checkpoint_pad_",0) == 0 ||
                    model.name.rfind("door_",0) == 0 ||
                    model.name.rfind("floor",0) == 0 ||
                    model.name.rfind("patrol_cam",0) == 0  ||
                    model.name.rfind("logical_camera_rig", 0 ) == 0 ||
                    model.name.rfind("rosbot", 0) == 0 ) 
                {
                    continue;
                }
                else {
                    current_stamp.header.frame_id = this->last_image_->header.frame_id;
                    current_stamp.header.stamp = this->last_image_->header.stamp;
                    current_stamp.pose = model.pose;

                    try {
                        // Convert postion in the buffer
                        auto pose_in_odom = tf_buffer_->transform(current_stamp, "odom", tf2::durationFromSec((0.1))); // standard wait time

                        // We want to add this to our Detect object report
                        gp2_interfaces::msg::DetectedObject d_object; 
                        d_object.name = model.name;
                        d_object.position = pose_in_odom.pose.position; 
                        report.objects.push_back(d_object);
                        RCLCPP_INFO_STREAM(get_logger(), "checkpoint " << report.checkpoint_id << ": " << model.name << " at (" << pose_in_odom.pose.position.x << ", " << pose_in_odom.pose.position.y << ", " << pose_in_odom.pose.position.z << ")");
                    }
                    catch (const tf2::TransformException & ex) {
                        RCLCPP_WARN_STREAM(get_logger(), " wasn't able to set data" << ex.what());
                    }
                }
            }
        }
    }

    // ---------- decide ----------
    if (msg->outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_REACHED) {
        if (last_scan_ == nullptr) {
            RCLCPP_WARN_STREAM(get_logger(), "no scan yet");
            return;
        }
        double range{average_of_the_cone_head(*last_scan_)};      
        report.range_m = range;

        if (is_door) {
            if (std::abs(range - doorway_distance_m_[index] ) <= door_tolerance_m_) {         
                report.result = gp2_interfaces::msg::InspectionReport::RESULT_DOOR_CLOSED;
                logged_result = "door closed";
            } else {
                report.result = gp2_interfaces::msg::InspectionReport::RESULT_DOOR_OPEN;
                logged_result = "door open";
            }
        } else {
            if (range < blocked_range_m_) {
                report.result = gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED;
                logged_result = "blocked";
            } else {
                report.result = gp2_interfaces::msg::InspectionReport::RESULT_CLEAR;
                logged_result = "clear";
            }
        }
    }
    else if (msg->outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_OBSTACLE) {                         // OBSTACLE
        report.result =  gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED;
        logged_result = "blocked";
    }
    else {                                                   // TIMED_OUT or REJECTED
        report.result =  gp2_interfaces::msg::InspectionReport::RESULT_NOT_REACHED;
        logged_result = "not reached";
    }
    
    publisher_inspect_->publish(report);
    RCLCPP_INFO_STREAM(get_logger(), "checkpoint " << report.checkpoint_id << " (" << logged_kind
                       << "): " << logged_result << ", average " << report.range_m << " m");

    std::size_t next{index + 1};
    if (next >= checkpoint_ids_.size()) {
        RCLCPP_INFO_STREAM(get_logger(), "patrol complete" );
        return;
    }

    current_checkpoint_id_ = static_cast<uint32_t>(checkpoint_ids_[next]);
    if (!paused_) {
        send_current_goal();
    }

}


// Took this from andrew code
double gp2_patrol::MissionNode::average_of_the_cone_head(const sensor_msgs::msg::LaserScan &scan) const {

    const double half_angle{cone_half_angle_deg_ * std::numbers::pi / 180.0};
    double range_sum{0.0};
    std::size_t valid_count{0};
    const double forward_angle_rad{scan.angle_min + static_cast<double>(straight_ahead_index_) * scan.angle_increment};

    for (std::size_t i{0}; i < scan.ranges.size(); ++i) {
        const double range_m{scan.ranges[i]};

        if (!std::isfinite(range_m) || range_m < scan.range_min || range_m > scan.range_max) {
            continue;
        }
        const double angle_rad{scan.angle_min + static_cast<double>(i) * scan.angle_increment};
        const double diff{angle_rad - forward_angle_rad};                         
        const double angle_error{std::atan2(std::sin(diff), std::cos(diff))};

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