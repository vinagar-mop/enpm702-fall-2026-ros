/**
 * @file controller_main.cpp
 * @author Andrew Schug (aschug@umd.edu)
 * @brief Initializes and runs the checkpoint navigation controller node
 * @version 0.1
 * @date 2026-12-04
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "gp2_patrol/controller_node.hpp"

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node{std::make_shared<gp2_patrol::ControllerNode>()};
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}