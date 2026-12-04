#include "mission/mission_node.hpp"

#include <string>

void gp2_patrol::MissionNode::subscriber_scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    this->last_scan_ = msg;
}

void gp2_patrol::MissionNode::subscriber_patrol_status_callback(const gp2_interfaces::msg::PatrolStatus::SharedPtr msg)
{
}

void gp2_patrol::MissionNode::subscriber_checkoutpoint_result_callback(const gp2_interfaces::msg::CheckpointResult::SharedPtr msg)
{

    if (msg->checkpoint_id == this->current_checkpoint_id_)
    {
        RCLCPP_WARN_STREAM(get_logger(), "Current ID doesn't line up with my ID.");
        return;
    }

    // OUTCOME_REACHED
    // OUTCOME_OBSTACLE
    // OUTCOME_CANCELLED
    // OUTCOME_TIMED_OUT
    // OUTCOME_REJECTED

    if (msg->outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_CANCELLED)
    {
        return
    }

    gp2_interfaces::msg::InspectionReport report{};
    std::string logged_kind{};
    std::string logged_result{};
    if (msg->outcome == gp2_interfaces::msg::CheckpointResult::OUTCOME_REACHED)
    {
        if (this->last_scan_ == sensor_msgs::msg::LaserScan::SharedPtr)
        {
            return;
        }
        else if (door_tolerance_m < 1.0)
        {
            // report.result = gp2_interfaces::msg::InspectionReport::
            logged_result = "blocked";
        }
        else
        {
            report= gp2_interfaces::msg::InspectionReport::RESULT_BLOCKED;
            logged_result = "clear";
        }
        logged_kind = "room";
    }
    else if (msg->kind == gp2_interfaces::msg::CheckpointResult::OUTCOME_OBSTACLE)
    {
        if (middle_beam < 1.0)
        {
            report.result = gp2_interfaces::msg::InspectionReport::RESULT_DOOR_CLOSED;
            logged_result = "door closed";
        }
        else
        {
            report.result = gp2_interfaces::msg::InspectionReport::RESULT_DOOR_OPEN;
            logged_result = "door open";
        }
        logged_kind = "door";
    }
    else
    {
        RCLCPP_WARN_STREAM(get_logger(), "arrival kind was incorrect and dropped message.");
        return;
    }

    // Setting up report header for the time stamp
    report.header.stamp = now();
    report.checkpoint_id = msg->checkpoint_id;
    report.range_m = middle_beam;

    publisher_checkpoint_goal_->publish(report);

    RCLCPP_INFO_STREAM(get_logger(), "checkpoint " << report.checkpoint_id << " (" << logged_kind << "): " << logged_result << ", range " << report.range_m << " m");
    return;
}

// double cone_average(scan):

//     center      = 0;                          // TODO: param straight_ahead_index
//     half_angle  = 10 * degrees → radians       // TODO: param cone_half_angle_deg
//     n           = round(half_angle / scan.angle_increment)   // beams per side
//     size        = number of entries in scan.ranges

//     sum   = 0
//     count = 0

//     for offset from -n to +n:
//         index = (center + offset + size) mod size     // wraps -1 → last beam
//         r     = scan.ranges[index]
//         if r is finite:
//             sum   = sum + r
//             count = count + 1

//     if count == 0:
//         return "no reading"          // every beam was inf → treat as open
//     return sum / count