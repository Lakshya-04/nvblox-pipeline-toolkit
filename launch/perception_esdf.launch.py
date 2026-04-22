"""Perception → ESDF pipeline launch.

Composable node layout:

    depth sources (cameras / LiDARs) ──► nvblox_node ──► ESDF topic
                                                     ──► mesh topic
                                                     ──► occupancy topic

Adapt the `depth_topics` and `camera_infos` lists to your robot. One entry per depth source.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description() -> LaunchDescription:
    this_dir = Path(__file__).resolve().parent.parent

    # ── Launch arguments ─────────────────────────────────────────────────
    nvblox_config_arg = DeclareLaunchArgument(
        "nvblox_config",
        default_value=str(this_dir / "config" / "nvblox_esdf.yaml"),
        description="Path to nvblox ESDF config YAML",
    )

    global_frame_arg = DeclareLaunchArgument(
        "global_frame",
        default_value="odom",
        description="Fixed frame for voxel storage",
    )

    base_frame_arg = DeclareLaunchArgument(
        "base_frame",
        default_value="base_link",
        description="Robot base frame",
    )

    # ── nvblox composable node ───────────────────────────────────────────
    nvblox_composable = ComposableNode(
        package="nvblox_ros",
        plugin="nvblox::NvbloxNode",
        name="nvblox_node",
        parameters=[
            LaunchConfiguration("nvblox_config"),
            {
                "global_frame": LaunchConfiguration("global_frame"),
                "pose_frame": LaunchConfiguration("base_frame"),
                "use_sim_time": False,
            },
        ],
        remappings=[
            # Remap inputs to your sensors. Adapt for your robot.
            # Example for a RealSense:
            #   ("depth/image", "/camera/depth/image_rect_raw"),
            #   ("depth/camera_info", "/camera/depth/camera_info"),
            #   ("color/image", "/camera/color/image_raw"),
            #   ("color/camera_info", "/camera/color/camera_info"),
            # Example for a LiDAR (after structured depth conversion):
            #   ("depth/image", "/lidar_front/structured_depth/image"),
            #   ("depth/camera_info", "/lidar_front/structured_depth/camera_info"),
        ],
    )

    container = ComposableNodeContainer(
        name="nvblox_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[nvblox_composable],
        output="screen",
    )

    return LaunchDescription([
        nvblox_config_arg,
        global_frame_arg,
        base_frame_arg,
        container,
    ])
