// SPDX-License-Identifier: MIT
// C++ ROS 2 node: wall extrapolation via 2D column projection.
// See reference/wall_extrapolation_node.py and docs/09_wall_extrapolation.md.

#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <Eigen/Core>

namespace nvblox_toolkit
{

class WallExtrapolationNode : public rclcpp::Node
{
public:
    explicit WallExtrapolationNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    void loadParameters();
    rcl_interfaces::msg::SetParametersResult onParamsSet(
        const std::vector<rclcpp::Parameter> & params);

    void onInputCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
    void onSuppressionCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

    std::vector<Eigen::Vector3f> transformToOutputFrame(
        const sensor_msgs::msg::PointCloud2 & msg) const;

    std::vector<Eigen::Vector3f> generateColumns(
        const std::vector<Eigen::Vector3f> & wall_hits,
        const std::unordered_set<uint64_t> & suppression_voxels) const;

    void publishCloud(const std::vector<Eigen::Vector3f> & pts, const rclcpp::Time & stamp);

    // Config (cached from params)
    bool m_enable{true};
    std::string m_input_topic;
    std::string m_output_topic;
    std::string m_output_frame;
    std::string m_suppression_topic;

    float m_detect_z_min{0.15f};
    float m_detect_z_max{3.5f};
    float m_col_z_min{0.075f};
    float m_col_z_max{2.5f};
    float m_xy_cell{0.05f};
    float m_z_step{0.05f};
    float m_crop_half_xy{10.0f};
    float m_suppress_radius{0.1f};
    bool m_input_qos_be{true};

    // State
    std::mutex m_suppression_mutex;
    std::unordered_set<uint64_t> m_suppression_voxels;

    // I/O
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_sub;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr m_suppress_sub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_pub;

    // TF
    std::unique_ptr<tf2_ros::Buffer> m_tf_buffer;
    std::unique_ptr<tf2_ros::TransformListener> m_tf_listener;

    // Dynamic-param callback handle
    OnSetParametersCallbackHandle::SharedPtr m_param_cb;
};

}  // namespace nvblox_toolkit
