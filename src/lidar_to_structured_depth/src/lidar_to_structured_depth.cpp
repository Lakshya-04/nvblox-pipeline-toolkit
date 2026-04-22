// SPDX-License-Identifier: MIT
#include "lidar_to_structured_depth/lidar_to_structured_depth.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

#include <rclcpp/qos.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_listener.h>

namespace nvblox_toolkit
{

LidarToStructuredDepth::LidarToStructuredDepth(const rclcpp::NodeOptions & options)
: rclcpp::Node("lidar_to_structured_depth", options)
{
    loadParameters();

    m_K = computeIntrinsics();

    m_tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    m_tf_listener = std::make_unique<tf2_ros::TransformListener>(*m_tf_buffer);

    auto qos = rclcpp::QoS(5).best_effort().durability_volatile();
    m_depth_pub = this->create_publisher<sensor_msgs::msg::Image>(
        m_output_topic + "/image", qos);
    m_info_pub = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        m_output_topic + "/camera_info", qos);

    setupInputs();

    RCLCPP_INFO(
        this->get_logger(),
        "lidar_to_structured_depth ready: %zu input(s) -> %s, %dx%d, "
        "HFOV=%.0f deg VFOV=%.0f deg, range [%.1f, %.1f] m",
        m_input_topics.size(), m_output_topic.c_str(), m_width, m_height,
        m_h_fov_rad * 180.0 / M_PI, m_v_fov_rad * 180.0 / M_PI,
        m_min_range, m_max_range);
}

void LidarToStructuredDepth::loadParameters()
{
    m_input_topics = this->declare_parameter<std::vector<std::string>>(
        "input_topics", std::vector<std::string>{});
    // Strip any empty entries (YAML may leave a single blank).
    m_input_topics.erase(
        std::remove_if(m_input_topics.begin(), m_input_topics.end(),
                       [](const std::string & s) { return s.empty(); }),
        m_input_topics.end());

    m_output_topic = this->declare_parameter<std::string>("output_topic", "/structured_depth");
    m_output_frame = this->declare_parameter<std::string>("output_frame", "odom");

    m_width = this->declare_parameter<int>("image_width", 1024);
    m_height = this->declare_parameter<int>("image_height", 64);
    double h_fov_deg = this->declare_parameter<double>("h_fov_deg", 360.0);
    double v_fov_deg = this->declare_parameter<double>("v_fov_deg", 30.0);
    m_h_fov_rad = h_fov_deg * M_PI / 180.0;
    m_v_fov_rad = v_fov_deg * M_PI / 180.0;

    m_min_range = static_cast<float>(this->declare_parameter<double>("min_range_m", 0.1));
    m_max_range = static_cast<float>(this->declare_parameter<double>("max_range_m", 10.0));
    m_min_elev = static_cast<float>(this->declare_parameter<double>("min_elevation_m", -1.0));
    m_max_elev = static_cast<float>(this->declare_parameter<double>("max_elevation_m", 3.0));

    auto mask = this->declare_parameter<std::vector<double>>("body_mask", std::vector<double>{});
    if (mask.size() == 6) {
        Eigen::Vector3f c(static_cast<float>(mask[0]), static_cast<float>(mask[1]), static_cast<float>(mask[2]));
        Eigen::Vector3f s(static_cast<float>(mask[3]) * 0.5f,
                          static_cast<float>(mask[4]) * 0.5f,
                          static_cast<float>(mask[5]) * 0.5f);
        m_body_mask_min = c - s;
        m_body_mask_max = c + s;
        m_has_body_mask = true;
    }
}

void LidarToStructuredDepth::setupInputs()
{
    auto qos = rclcpp::QoS(5).best_effort().durability_volatile();
    for (const auto & topic : m_input_topics) {
        auto & entry = m_inputs[topic];
        entry.topic = topic;
        entry.ready = false;
        entry.sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            topic, qos,
            [this, topic](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
                onCloud(msg, topic);
            });
    }
}

Eigen::Matrix3d LidarToStructuredDepth::computeIntrinsics() const
{
    double fx = static_cast<double>(m_width) / (2.0 * std::tan(m_h_fov_rad / 2.0));
    double fy = static_cast<double>(m_height) / (2.0 * std::tan(m_v_fov_rad / 2.0));
    double cx = static_cast<double>(m_width) / 2.0;
    double cy = static_cast<double>(m_height) / 2.0;
    Eigen::Matrix3d K;
    K << fx, 0.0, cx,
         0.0, fy, cy,
         0.0, 0.0, 1.0;
    return K;
}

void LidarToStructuredDepth::onCloud(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg,
    const std::string & topic)
{
    auto transformed = transformCloud(*msg);
    if (transformed.empty()) {
        return;
    }
    auto filtered = filter(transformed);

    std::vector<Eigen::Vector3f> merged;
    rclcpp::Time stamp;

    {
        std::lock_guard<std::mutex> lock(m_state_mutex);
        auto it = m_inputs.find(topic);
        if (it == m_inputs.end()) return;
        it->second.latest_pts = std::move(filtered);
        it->second.ready = true;

        const bool all_ready = std::all_of(
            m_inputs.begin(), m_inputs.end(),
            [](const auto & kv) { return kv.second.ready; });
        if (!all_ready) return;

        for (auto & kv : m_inputs) {
            merged.insert(merged.end(), kv.second.latest_pts.begin(), kv.second.latest_pts.end());
        }
        stamp = msg->header.stamp;
    }

    publishDepth(merged, stamp);
}

std::vector<Eigen::Vector3f>
LidarToStructuredDepth::transformCloud(const sensor_msgs::msg::PointCloud2 & msg) const
{
    std::vector<Eigen::Vector3f> out;

    geometry_msgs::msg::TransformStamped tf_stamped;
    try {
        tf_stamped = m_tf_buffer->lookupTransform(
            m_output_frame, msg.header.frame_id,
            tf2_ros::fromMsg(msg.header.stamp),
            tf2::durationFromSec(0.2));
    } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "TF lookup failed: %s", ex.what());
        return out;
    }

    Eigen::Isometry3f T = tf2::transformToEigen(tf_stamped).cast<float>();

    out.reserve(msg.width);
    sensor_msgs::PointCloud2ConstIterator<float> it_x(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(msg, "z");
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
        if (std::isnan(*it_x) || std::isnan(*it_y) || std::isnan(*it_z)) continue;
        Eigen::Vector3f p_local(*it_x, *it_y, *it_z);
        out.push_back(T * p_local);
    }
    return out;
}

std::vector<Eigen::Vector3f>
LidarToStructuredDepth::filter(const std::vector<Eigen::Vector3f> & pts) const
{
    std::vector<Eigen::Vector3f> out;
    out.reserve(pts.size());
    for (const auto & p : pts) {
        const float r = p.norm();
        if (r < m_min_range || r > m_max_range) continue;
        if (p.z() < m_min_elev || p.z() > m_max_elev) continue;
        if (m_has_body_mask) {
            if (p.x() >= m_body_mask_min.x() && p.x() <= m_body_mask_max.x() &&
                p.y() >= m_body_mask_min.y() && p.y() <= m_body_mask_max.y() &&
                p.z() >= m_body_mask_min.z() && p.z() <= m_body_mask_max.z()) {
                continue;
            }
        }
        out.push_back(p);
    }
    return out;
}

void LidarToStructuredDepth::publishDepth(
    const std::vector<Eigen::Vector3f> & pts, const rclcpp::Time & stamp)
{
    if (pts.empty()) return;

    // Depth image buffer — init to "no measurement" (0.0f by nvblox convention)
    // To implement "nearest wins": track best range per pixel, update only if closer.
    std::vector<float> depth(static_cast<std::size_t>(m_width) * m_height, 0.0f);
    std::vector<float> best_range(static_cast<std::size_t>(m_width) * m_height,
                                   std::numeric_limits<float>::infinity());

    const float half_w = static_cast<float>(m_h_fov_rad / 2.0);
    const float half_v = static_cast<float>(m_v_fov_rad / 2.0);

    for (const auto & p : pts) {
        const float r = p.norm();
        if (r < 1e-6f) continue;

        const float azim = std::atan2(p.y(), p.x());
        const float elev = std::asin(p.z() / r);

        const int col = static_cast<int>(((azim + half_w) / m_h_fov_rad) * m_width);
        const int row = static_cast<int>(((half_v - elev) / m_v_fov_rad) * m_height);
        if (col < 0 || col >= m_width || row < 0 || row >= m_height) continue;

        const std::size_t idx = static_cast<std::size_t>(row) * m_width + col;
        if (r < best_range[idx]) {
            best_range[idx] = r;
            depth[idx] = r;
        }
    }

    // Publish depth image
    sensor_msgs::msg::Image img;
    img.header.stamp = stamp;
    img.header.frame_id = m_output_frame;
    img.height = static_cast<uint32_t>(m_height);
    img.width = static_cast<uint32_t>(m_width);
    img.encoding = "32FC1";
    img.is_bigendian = 0;
    img.step = static_cast<uint32_t>(m_width) * 4;
    img.data.resize(depth.size() * sizeof(float));
    std::memcpy(img.data.data(), depth.data(), img.data.size());
    m_depth_pub->publish(std::move(img));

    // Camera info
    sensor_msgs::msg::CameraInfo info;
    info.header.stamp = stamp;
    info.header.frame_id = m_output_frame;
    info.height = static_cast<uint32_t>(m_height);
    info.width = static_cast<uint32_t>(m_width);
    info.distortion_model = "plumb_bob";
    info.d = {0.0, 0.0, 0.0, 0.0, 0.0};
    info.k = {
        m_K(0, 0), m_K(0, 1), m_K(0, 2),
        m_K(1, 0), m_K(1, 1), m_K(1, 2),
        m_K(2, 0), m_K(2, 1), m_K(2, 2),
    };
    info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    info.p = {
        m_K(0, 0), m_K(0, 1), m_K(0, 2), 0.0,
        m_K(1, 0), m_K(1, 1), m_K(1, 2), 0.0,
        m_K(2, 0), m_K(2, 1), m_K(2, 2), 0.0,
    };
    m_info_pub->publish(std::move(info));
}

}  // namespace nvblox_toolkit
