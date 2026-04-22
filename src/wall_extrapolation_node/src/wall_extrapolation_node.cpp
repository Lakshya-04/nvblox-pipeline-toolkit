// SPDX-License-Identifier: MIT
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "wall_extrapolation_node/wall_extrapolation.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<nvblox_toolkit::WallExtrapolationNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
