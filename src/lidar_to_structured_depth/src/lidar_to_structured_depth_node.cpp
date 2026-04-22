// SPDX-License-Identifier: MIT
// Entry point for lidar_to_structured_depth C++ node.

#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "lidar_to_structured_depth/lidar_to_structured_depth.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<nvblox_toolkit::LidarToStructuredDepth>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
