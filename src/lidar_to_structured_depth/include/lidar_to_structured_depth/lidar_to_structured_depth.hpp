// SPDX-License-Identifier: MIT
// C++ ROS 2 node: convert N LiDAR PointCloud2 streams → structured depth image.
// See reference/lidar_to_structured_depth_node.py for the Python version
// and docs/03_depth_pipeline.md for the rationale.

#pragma once

#include <array>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace nvblox_toolkit
{

struct LidarInput
{
    std::string topic;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub;
    std::vector<Eigen::Vector3f> latest_pts;
    bool ready{false};
};

class LidarToStructuredDepth : public rclcpp::Node
{
public:
    explicit LidarToStructuredDepth(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
    // Parameters / setup
    void loadParameters();
    void setupInputs();
    Eigen::Matrix3d computeIntrinsics() const;

    // Callbacks
    void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg, const std::string & topic);

    // Processing
    std::vector<Eigen::Vector3f> transformCloud(const sensor_msgs::msg::PointCloud2 & msg) const;
    std::vector<Eigen::Vector3f> filter(const std::vector<Eigen::Vector3f> & pts) const;
    void publishDepth(
        const std::vector<Eigen::Vector3f> & merged,
        const rclcpp::Time & stamp);

    // Config (cached from params)
    std::vector<std::string> m_input_topics;
    std::string m_output_topic;
    std::string m_output_frame;

    int m_width{1024};
    int m_height{64};
    double m_h_fov_rad{2.0 * M_PI};
    double m_v_fov_rad{M_PI / 6.0};

    float m_min_range{0.1f};
    float m_max_range{10.0f};
    float m_min_elev{-1.0f};
    float m_max_elev{3.0f};

    bool m_has_body_mask{false};
    Eigen::Vector3f m_body_mask_min{Eigen::Vector3f::Zero()};
    Eigen::Vector3f m_body_mask_max{Eigen::Vector3f::Zero()};

    Eigen::Matrix3d m_K;

    // State
    std::unordered_map<std::string, LidarInput> m_inputs;
    std::mutex m_state_mutex;

    // I/O
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr m_depth_pub;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr m_info_pub;

    // TF
    std::unique_ptr<tf2_ros::Buffer> m_tf_buffer;
    std::unique_ptr<tf2_ros::TransformListener> m_tf_listener;
};

}  // namespace nvblox_toolkit
