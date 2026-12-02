/**
 * @file patrol_status_main.cpp
 * @author Jacob Collier-Tenison (jacobct@umd.edu)
 * @brief Creates a patrol status node and uses rclcpp to spin
 * 
 */

#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "gp2_patrol/patrol_status_node.hpp"


int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    // Initializing the node and keeping it running.
    auto node_operator{std::make_shared<gp2_patrol::PatrolStatusNode>()};
    rclcpp::spin(node_operator);
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
}
