#include <memory>

#include "rclcpp/rclcpp.hpp"

#include "mission/mission_node.hpp"

#include "gp2_patrol/patrol_log_node.hpp"    // add this include

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);

    auto node_mission{std::make_shared<gp2_patrol::MissionNode>()};
    auto node_log{std::make_shared<gp2_patrol::PatrolLogNode>()};                    // the other node's class

    rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions{}, 2};   
    executor.add_node(node_mission);
    executor.add_node(node_log);
    executor.spin();                                            // runs until Ctrl+C

    rclcpp::shutdown();
}