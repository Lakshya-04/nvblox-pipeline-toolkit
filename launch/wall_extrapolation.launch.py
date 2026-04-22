"""Launch wall_extrapolation_node standalone.

Usage:
    ros2 launch <your_pkg> wall_extrapolation.launch.py \\
        enable_wall_extrude:=true \\
        input_topic:=/lidar_front/points \\
        output_topic:=/lidar_front/points_extrapolated
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    this_dir = Path(__file__).resolve().parent.parent
    default_config = this_dir / "config" / "wall_extrapolation.yaml"

    config_arg = DeclareLaunchArgument(
        "config_file",
        default_value=str(default_config),
        description="YAML with wall extrapolation params",
    )
    enable_arg = DeclareLaunchArgument(
        "enable_wall_extrude",
        default_value="true",
        description="Master toggle — disable to passthrough the cloud",
    )
    input_topic_arg = DeclareLaunchArgument(
        "input_topic",
        default_value="/nav_lidar/points",
        description="Input PointCloud2 topic",
    )
    output_topic_arg = DeclareLaunchArgument(
        "output_topic",
        default_value="/nav_lidar/points_extrapolated",
        description="Output topic (feeds nvblox or TSDF builder)",
    )
    output_frame_arg = DeclareLaunchArgument(
        "output_frame",
        default_value="odom",
        description="Frame to republish points in",
    )

    node = Node(
        package="nvblox_pipeline_toolkit",   # adapt to your package name
        executable="wall_extrapolation_node",
        name="wall_extrapolation_node",
        output="screen",
        parameters=[
            LaunchConfiguration("config_file"),
            {
                "enable_wall_extrude": LaunchConfiguration("enable_wall_extrude"),
                "input_topic": LaunchConfiguration("input_topic"),
                "output_topic": LaunchConfiguration("output_topic"),
                "output_frame": LaunchConfiguration("output_frame"),
            },
        ],
    )

    return LaunchDescription([
        config_arg,
        enable_arg,
        input_topic_arg,
        output_topic_arg,
        output_frame_arg,
        node,
    ])
