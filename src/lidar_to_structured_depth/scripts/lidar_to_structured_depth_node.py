#!/usr/bin/env python3
"""Convert LiDAR PointCloud2 to a structured depth image for nvblox.

nvblox natively consumes depth images (sensor_msgs/Image). LiDARs publish
PointCloud2. This node projects each point into a virtual pinhole camera
and fills a 2D image where pixel values = range.

Features:
  - Multi-LiDAR input with per-sensor ready tracking (no race condition)
  - TF-based transform to a common output frame
  - Configurable virtual camera FOV + resolution
  - Optional body-mask (exclude points inside the robot's collision volume)
  - Optional range/elevation filters

Publishes:
  - <output_topic>/image       (sensor_msgs/Image, TYPE_32FC1 metres)
  - <output_topic>/camera_info (sensor_msgs/CameraInfo, virtual pinhole intrinsics)

Use as the depth input for nvblox when you have a LiDAR but no RGBD camera.

Generic: works with any LiDAR publishing sensor_msgs/PointCloud2 (Livox,
Velodyne, Ouster, Hesai, etc.).
"""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Header


class LidarToStructuredDepthNode(Node):
    def __init__(self):
        super().__init__("lidar_to_structured_depth")

        # ── Topics / frames ──────────────────────────────────────────────
        self.declare_parameter("input_topics", [""])
        self.declare_parameter("output_topic", "/structured_depth")
        self.declare_parameter("output_frame", "odom")

        # ── Virtual pinhole camera ──────────────────────────────────────
        self.declare_parameter("image_width", 1024)
        self.declare_parameter("image_height", 64)
        self.declare_parameter("h_fov_deg", 360.0)  # horizontal FOV (full panorama = 360)
        self.declare_parameter("v_fov_deg", 30.0)   # vertical FOV around output_frame horizon

        # ── Range / filter ──────────────────────────────────────────────
        self.declare_parameter("min_range_m", 0.1)
        self.declare_parameter("max_range_m", 10.0)
        self.declare_parameter("min_elevation_m", -1.0)   # m above output_frame origin
        self.declare_parameter("max_elevation_m", 3.0)

        # ── Body mask: exclude points inside a box (robot body reflection) ──
        # Format: [cx, cy, cz, sx, sy, sz] — center + full-extent sizes.
        # Leave empty list for no mask.
        self.declare_parameter("body_mask", [])

        # ── QoS ──────────────────────────────────────────────────────────
        self.declare_parameter("input_qos_best_effort", True)

        self._reload_params()

        # ── I/O ─────────────────────────────────────────────────────────
        qos = QoSProfile(
            depth=5,
            reliability=(
                ReliabilityPolicy.BEST_EFFORT if self._input_qos_be else ReliabilityPolicy.RELIABLE
            ),
            durability=DurabilityPolicy.VOLATILE,
        )

        self._depth_pub = self.create_publisher(
            Image, self._output_topic + "/image", qos
        )
        self._info_pub = self.create_publisher(
            CameraInfo, self._output_topic + "/camera_info", qos
        )

        # Per-sensor state for race-free merging
        self._latest: Dict[str, np.ndarray] = {}
        self._sensor_ready: Dict[str, bool] = {t: False for t in self._input_topics if t}

        for topic in self._input_topics:
            if not topic:
                continue
            self.create_subscription(
                PointCloud2, topic,
                lambda m, t=topic: self._on_cloud(m, t),
                qos,
            )

        # TF
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # Precompute camera intrinsics
        self._K = self._compute_intrinsics()

        self.get_logger().info(
            f"lidar_to_structured_depth: {len(self._input_topics)} input(s) → "
            f"{self._output_topic}, {self._width}x{self._height}, "
            f"FOV {self._h_fov:.0f}x{self._v_fov:.0f} deg, "
            f"range [{self._min_range:.1f}, {self._max_range:.1f}] m"
        )

    def _reload_params(self) -> None:
        g = self.get_parameter
        self._input_topics = [t for t in g("input_topics").value if t]
        self._output_topic = g("output_topic").value
        self._output_frame = g("output_frame").value
        self._width = int(g("image_width").value)
        self._height = int(g("image_height").value)
        self._h_fov = float(g("h_fov_deg").value)
        self._v_fov = float(g("v_fov_deg").value)
        self._min_range = float(g("min_range_m").value)
        self._max_range = float(g("max_range_m").value)
        self._min_elev = float(g("min_elevation_m").value)
        self._max_elev = float(g("max_elevation_m").value)
        self._input_qos_be = g("input_qos_best_effort").value

        mask_params = list(g("body_mask").value)
        self._body_mask = None
        if len(mask_params) == 6:
            c = np.array(mask_params[:3], dtype=np.float32)
            s = np.array(mask_params[3:], dtype=np.float32)
            self._body_mask = (c - s / 2, c + s / 2)  # (min, max) corners

    def _compute_intrinsics(self) -> np.ndarray:
        """K matrix for a virtual pinhole camera with the configured FOV."""
        fx = self._width / (2.0 * math.tan(math.radians(self._h_fov) / 2.0))
        fy = self._height / (2.0 * math.tan(math.radians(self._v_fov) / 2.0))
        cx = self._width / 2.0
        cy = self._height / 2.0
        K = np.array([
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        return K

    # ── Callbacks ───────────────────────────────────────────────────────

    def _on_cloud(self, msg: PointCloud2, topic: str) -> None:
        pts = self._transform_cloud(msg)
        if pts is None or len(pts) == 0:
            return

        pts = self._filter(pts)
        self._latest[topic] = pts
        self._sensor_ready[topic] = True

        # Only publish when ALL configured inputs have produced at least one frame
        if not all(self._sensor_ready.values()):
            return

        merged = np.vstack([self._latest[t] for t in self._input_topics if t in self._latest])
        self._publish_depth(merged, msg.header.stamp)

    # ── Filtering ────────────────────────────────────────────────────────

    def _filter(self, pts: np.ndarray) -> np.ndarray:
        """Apply range, elevation, and body-mask filters."""
        if len(pts) == 0:
            return pts
        ranges = np.linalg.norm(pts, axis=1)
        mask = (ranges >= self._min_range) & (ranges <= self._max_range)
        mask &= (pts[:, 2] >= self._min_elev) & (pts[:, 2] <= self._max_elev)
        if self._body_mask is not None:
            lo, hi = self._body_mask
            inside = np.all((pts >= lo) & (pts <= hi), axis=1)
            mask &= ~inside
        return pts[mask]

    # ── TF transform ────────────────────────────────────────────────────

    def _transform_cloud(self, msg: PointCloud2) -> Optional[np.ndarray]:
        try:
            trans = self._tf_buffer.lookup_transform(
                self._output_frame,
                msg.header.frame_id,
                rclpy.time.Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.2),
            )
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f"TF lookup failed: {e}", throttle_duration_sec=2.0)
            return None

        q = trans.transform.rotation
        t = trans.transform.translation
        w, x, y, z = q.w, q.x, q.y, q.z
        R = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w)],
            [2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)],
        ], dtype=np.float32)
        T_xyz = np.array([t.x, t.y, t.z], dtype=np.float32)

        pts_iter = pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        pts = np.array(list(pts_iter), dtype=np.float32)
        if len(pts) == 0:
            return pts

        return (R @ pts.T).T + T_xyz

    # ── Depth image generation ──────────────────────────────────────────

    def _publish_depth(self, pts: np.ndarray, stamp) -> None:
        """Project points into the virtual pinhole and fill a depth image."""
        if len(pts) == 0:
            return

        # Spherical coordinates centered at output_frame origin
        # (treating output_frame as the virtual camera's optical center)
        ranges = np.linalg.norm(pts, axis=1)
        # Azimuth: atan2(y, x) → [-π, π]. Elevation: asin(z / r) → [-π/2, π/2].
        azim = np.arctan2(pts[:, 1], pts[:, 0])
        elev = np.arcsin(pts[:, 2] / np.maximum(ranges, 1e-6))

        # Map to pixel coords
        #   col: 0 at -H_FOV/2, W at +H_FOV/2
        #   row: 0 at +V_FOV/2 (up), H at -V_FOV/2 (down) — standard image coords
        h_fov_rad = math.radians(self._h_fov)
        v_fov_rad = math.radians(self._v_fov)
        col = ((azim + h_fov_rad / 2) / h_fov_rad * self._width).astype(np.int32)
        row = ((v_fov_rad / 2 - elev) / v_fov_rad * self._height).astype(np.int32)

        valid = (col >= 0) & (col < self._width) & (row >= 0) & (row < self._height)
        col = col[valid]
        row = row[valid]
        ranges = ranges[valid]

        # Build the depth image. Nearest-wins at each pixel.
        depth = np.full((self._height, self._width), np.inf, dtype=np.float32)
        # Flatten for scatter-min
        flat_idx = row * self._width + col
        order = np.argsort(-ranges)   # furthest first; later writes at same pixel = closer
        flat_flat = flat_idx[order]
        flat_range = ranges[order]
        depth_flat = depth.flatten()
        # Nearest wins: write ordered so closer overwrites farther
        # (we sorted farthest first, so last writes are closest)
        depth_flat[flat_flat] = flat_range
        depth = depth_flat.reshape(self._height, self._width)
        depth[depth == np.inf] = 0.0  # nvblox convention: 0 = no measurement

        # Publish
        img = Image()
        img.header = Header(stamp=stamp, frame_id=self._output_frame)
        img.height = self._height
        img.width = self._width
        img.encoding = "32FC1"
        img.is_bigendian = 0
        img.step = self._width * 4  # 4 bytes per float32
        img.data = depth.tobytes()
        self._depth_pub.publish(img)

        info = CameraInfo()
        info.header = img.header
        info.height = self._height
        info.width = self._width
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = self._K.flatten().tolist()
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        # Projection matrix P = [K | 0]
        p = np.hstack([self._K, np.zeros((3, 1))])
        info.p = p.flatten().tolist()
        self._info_pub.publish(info)


def main() -> None:
    rclpy.init()
    node = LidarToStructuredDepthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
