// SPDX-License-Identifier: MIT
#include "wall_extrapolation_node/wall_extrapolation.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_map>

#include <rclcpp/qos.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace nvblox_toolkit
{

namespace
{
// Hash an (ix, iy) cell into a 64-bit key (guaranteed unique for distinct integer pairs).
inline uint64_t packCellKey(int32_t ix, int32_t iy)
{
    return (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) |
            static_cast<uint64_t>(static_cast<uint32_t>(iy));
}

// 3D voxel key for suppression lookup.
inline uint64_t voxelKey(const Eigen::Vector3f & p, float r)
{
    const int32_t ix = static_cast<int32_t>(std::floor(p.x() / r));
    const int32_t iy = static_cast<int32_t>(std::floor(p.y() / r));
    const int32_t iz = static_cast<int32_t>(std::floor(p.z() / r));
    // FNV-style mix for 3D
    uint64_t h = 1469598103934665603ULL;
    h ^= static_cast<uint64_t>(static_cast<uint32_t>(ix));
    h *= 1099511628211ULL;
    h ^= static_cast<uint64_t>(static_cast<uint32_t>(iy));
    h *= 1099511628211ULL;
    h ^= static_cast<uint64_t>(static_cast<uint32_t>(iz));
    h *= 1099511628211ULL;
    return h;
}
}  // namespace

WallExtrapolationNode::WallExtrapolationNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("wall_extrapolation_node", options)
{
    loadParameters();

    m_tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    m_tf_listener = std::make_unique<tf2_ros::TransformListener>(*m_tf_buffer);

    auto qos = rclcpp::QoS(5);
    if (m_input_qos_be) {
        qos.best_effort();
    } else {
        qos.reliable();
    }
    qos.durability_volatile();

    m_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>(m_output_topic, qos);
    m_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        m_input_topic, qos,
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { onInputCloud(msg); });

    if (!m_suppression_topic.empty()) {
        m_suppress_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            m_suppression_topic, qos,
            [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { onSuppressionCloud(msg); });
    }

    m_param_cb = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & p) { return onParamsSet(p); });

    RCLCPP_INFO(
        this->get_logger(),
        "wall_extrapolation_node ready: enable=%s input=%s output=%s frame=%s "
        "detect_z=[%.2f,%.2f] column_z=[%.2f,%.2f] xy_cell=%.3f step=%.3f",
        m_enable ? "true" : "false",
        m_input_topic.c_str(), m_output_topic.c_str(), m_output_frame.c_str(),
        m_detect_z_min, m_detect_z_max, m_col_z_min, m_col_z_max,
        m_xy_cell, m_z_step);
}

void WallExtrapolationNode::loadParameters()
{
    m_enable = this->declare_parameter<bool>("enable_wall_extrude", true);
    m_input_topic = this->declare_parameter<std::string>("input_topic", "/nav_lidar/points");
    m_output_topic = this->declare_parameter<std::string>("output_topic", "/nav_lidar/points_extrapolated");
    m_output_frame = this->declare_parameter<std::string>("output_frame", "odom");
    m_suppression_topic = this->declare_parameter<std::string>("suppression_topic", "");

    m_detect_z_min = static_cast<float>(this->declare_parameter<double>("wall_detect_min_z_m", 0.15));
    m_detect_z_max = static_cast<float>(this->declare_parameter<double>("wall_detect_max_z_m", 3.5));
    m_col_z_min = static_cast<float>(this->declare_parameter<double>("wall_column_min_z_m", 0.075));
    m_col_z_max = static_cast<float>(this->declare_parameter<double>("wall_column_max_z_m", 2.5));
    m_xy_cell = static_cast<float>(this->declare_parameter<double>("wall_xy_cell_m", 0.05));
    m_z_step = static_cast<float>(this->declare_parameter<double>("wall_extrude_step_m", 0.05));
    m_crop_half_xy = static_cast<float>(this->declare_parameter<double>("crop_half_xy_m", 10.0));
    m_suppress_radius = static_cast<float>(this->declare_parameter<double>("suppress_radius_m", 0.1));

    m_input_qos_be = this->declare_parameter<bool>("input_qos_best_effort", true);
}

rcl_interfaces::msg::SetParametersResult
WallExtrapolationNode::onParamsSet(const std::vector<rclcpp::Parameter> & params)
{
    for (const auto & p : params) {
        if (p.get_name() == "enable_wall_extrude") {
            m_enable = p.as_bool();
            RCLCPP_INFO(this->get_logger(), "enable_wall_extrude = %s",
                        m_enable ? "true" : "false");
        } else if (p.get_name() == "wall_detect_min_z_m") {
            m_detect_z_min = static_cast<float>(p.as_double());
        } else if (p.get_name() == "wall_detect_max_z_m") {
            m_detect_z_max = static_cast<float>(p.as_double());
        } else if (p.get_name() == "wall_column_min_z_m") {
            m_col_z_min = static_cast<float>(p.as_double());
        } else if (p.get_name() == "wall_column_max_z_m") {
            m_col_z_max = static_cast<float>(p.as_double());
        } else if (p.get_name() == "wall_xy_cell_m") {
            m_xy_cell = static_cast<float>(p.as_double());
        } else if (p.get_name() == "wall_extrude_step_m") {
            m_z_step = static_cast<float>(p.as_double());
        } else if (p.get_name() == "crop_half_xy_m") {
            m_crop_half_xy = static_cast<float>(p.as_double());
        } else if (p.get_name() == "suppress_radius_m") {
            m_suppress_radius = static_cast<float>(p.as_double());
        }
    }
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    return res;
}

void WallExtrapolationNode::onSuppressionCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
    auto pts = transformToOutputFrame(*msg);
    if (pts.empty()) {
        std::lock_guard<std::mutex> lock(m_suppression_mutex);
        m_suppression_voxels.clear();
        return;
    }
    std::unordered_set<uint64_t> voxels;
    voxels.reserve(pts.size());
    for (const auto & p : pts) voxels.insert(voxelKey(p, m_suppress_radius));
    std::lock_guard<std::mutex> lock(m_suppression_mutex);
    m_suppression_voxels = std::move(voxels);
}

void WallExtrapolationNode::onInputCloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
    auto pts = transformToOutputFrame(*msg);
    if (pts.empty()) return;

    // Crop
    pts.erase(
        std::remove_if(pts.begin(), pts.end(), [this](const Eigen::Vector3f & p) {
            return std::abs(p.x()) > m_crop_half_xy || std::abs(p.y()) > m_crop_half_xy;
        }),
        pts.end());
    if (pts.empty()) return;

    if (!m_enable) {
        // Passthrough
        publishCloud(pts, msg->header.stamp);
        return;
    }

    // Wall-zone detection
    std::vector<Eigen::Vector3f> wall_hits;
    wall_hits.reserve(pts.size());
    for (const auto & p : pts) {
        if (p.z() >= m_detect_z_min && p.z() <= m_detect_z_max) {
            wall_hits.push_back(p);
        }
    }

    std::unordered_set<uint64_t> suppression;
    {
        std::lock_guard<std::mutex> lock(m_suppression_mutex);
        suppression = m_suppression_voxels;  // snapshot
    }

    auto cols = generateColumns(wall_hits, suppression);
    if (!cols.empty()) {
        pts.insert(pts.end(), cols.begin(), cols.end());
    }
    publishCloud(pts, msg->header.stamp);
}

std::vector<Eigen::Vector3f>
WallExtrapolationNode::generateColumns(
    const std::vector<Eigen::Vector3f> & wall_hits,
    const std::unordered_set<uint64_t> & suppression_voxels) const
{
    std::vector<Eigen::Vector3f> cols;
    if (wall_hits.empty()) return cols;

    // Quantize wall hits to XY grid, dedupe
    std::unordered_map<uint64_t, Eigen::Vector2f> cells;
    cells.reserve(wall_hits.size());
    for (const auto & p : wall_hits) {
        const int32_t ix = static_cast<int32_t>(std::floor(p.x() / m_xy_cell));
        const int32_t iy = static_cast<int32_t>(std::floor(p.y() / m_xy_cell));
        const uint64_t key = packCellKey(ix, iy);
        if (cells.find(key) == cells.end()) {
            cells.emplace(key, Eigen::Vector2f(
                (static_cast<float>(ix) + 0.5f) * m_xy_cell,
                (static_cast<float>(iy) + 0.5f) * m_xy_cell));
        }
    }

    const bool use_suppression = !suppression_voxels.empty() && m_suppress_radius > 0.0f;
    cols.reserve(cells.size() * static_cast<std::size_t>(
        std::ceil((m_col_z_max - m_col_z_min) / m_z_step + 1.0f)));

    for (const auto & kv : cells) {
        for (float z = m_col_z_min; z <= m_col_z_max; z += m_z_step) {
            Eigen::Vector3f candidate(kv.second.x(), kv.second.y(), z);
            if (use_suppression &&
                suppression_voxels.find(voxelKey(candidate, m_suppress_radius)) != suppression_voxels.end()) {
                continue;
            }
            cols.push_back(candidate);
        }
    }
    return cols;
}

std::vector<Eigen::Vector3f>
WallExtrapolationNode::transformToOutputFrame(const sensor_msgs::msg::PointCloud2 & msg) const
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
        out.push_back(T * Eigen::Vector3f(*it_x, *it_y, *it_z));
    }
    return out;
}

void WallExtrapolationNode::publishCloud(
    const std::vector<Eigen::Vector3f> & pts, const rclcpp::Time & stamp)
{
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stamp;
    cloud.header.frame_id = m_output_frame;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(pts.size());
    cloud.is_dense = true;
    cloud.is_bigendian = false;

    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pts.size());

    sensor_msgs::PointCloud2Iterator<float> it_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> it_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> it_z(cloud, "z");
    for (const auto & p : pts) {
        *it_x = p.x();
        *it_y = p.y();
        *it_z = p.z();
        ++it_x;
        ++it_y;
        ++it_z;
    }

    m_pub->publish(std::move(cloud));
}

}  // namespace nvblox_toolkit
