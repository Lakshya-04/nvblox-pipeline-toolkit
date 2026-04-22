#!/usr/bin/env python3
"""Wall extrapolation node: generate synthetic vertical columns from sparse LiDAR hits.

Reads a PointCloud2 (the robot's nav LiDAR typically), detects points within
a configured Z band ("wall zone"), projects them to a 2D XY grid, and
generates a full-height column at each occupied cell. Publishes the
augmented cloud for nvblox (or any TSDF builder) to consume.

Toggle at runtime:
    ros2 param set /wall_extrapolation_node enable_wall_extrude true|false

Generic — any LiDAR that publishes `sensor_msgs/PointCloud2` works.
See docs/09_wall_extrapolation.md for the motivation and full parameter list.
"""

from __future__ import annotations

from typing import Dict, Optional, Set, Tuple

import numpy as np
import rclpy
import tf2_ros
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2 as pc2
from rclpy.duration import Duration
from tf2_ros import TransformException


class WallExtrapolationNode(Node):
    def __init__(self):
        super().__init__("wall_extrapolation_node")

        # ── Parameters ─────────────────────────────────────────────────
        self.declare_parameter("enable_wall_extrude", True)
        self.declare_parameter("input_topic", "/nav_lidar/points")
        self.declare_parameter("output_topic", "/nav_lidar/points_extrapolated")
        self.declare_parameter("output_frame", "odom")
        self.declare_parameter("input_qos_best_effort", True)

        # Wall zone (Z band of valid wall observations)
        self.declare_parameter("wall_detect_min_z_m", 0.15)
        self.declare_parameter("wall_detect_max_z_m", 3.5)

        # Generated column extent (Z span of synthetic points)
        self.declare_parameter("wall_column_min_z_m", 0.075)
        self.declare_parameter("wall_column_max_z_m", 2.5)

        # XY grid cell size (match nvblox voxel_size)
        self.declare_parameter("wall_xy_cell_m", 0.05)

        # Z step for generated column points
        self.declare_parameter("wall_extrude_step_m", 0.05)

        # XY crop — ignore points beyond this distance from the output frame origin
        self.declare_parameter("crop_half_xy_m", 10.0)

        # Optional: suppression cloud topic (e.g. arm-mounted LiDAR)
        # If set, skip synthetic points within `suppress_radius_m` of these points.
        self.declare_parameter("suppression_topic", "")
        self.declare_parameter("suppress_radius_m", 0.1)

        self._reload_params()

        # Allow live parameter changes (toggle on/off, re-tune)
        self.add_on_set_parameters_callback(self._on_params_set)

        # ── I/O ────────────────────────────────────────────────────────
        qos = QoSProfile(
            depth=5,
            reliability=(
                ReliabilityPolicy.BEST_EFFORT
                if self._input_qos_be
                else ReliabilityPolicy.RELIABLE
            ),
            durability=DurabilityPolicy.VOLATILE,
        )
        self._pub = self.create_publisher(PointCloud2, self._output_topic, qos)
        self._sub = self.create_subscription(
            PointCloud2, self._input_topic, self._on_cloud, qos
        )
        self._suppress_sub = None
        self._suppression_points: Optional[np.ndarray] = None
        if self._suppression_topic:
            self._suppress_sub = self.create_subscription(
                PointCloud2, self._suppression_topic, self._on_suppression, qos
            )

        # TF
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self.get_logger().info(
            f"wall_extrapolation_node ready — "
            f"enable={self._enable}, input={self._input_topic}, "
            f"output={self._output_topic}, output_frame={self._output_frame}, "
            f"detect_z=[{self._detect_z_min:.2f}, {self._detect_z_max:.2f}], "
            f"column_z=[{self._col_z_min:.2f}, {self._col_z_max:.2f}], "
            f"xy_cell={self._xy_cell:.3f}, step={self._z_step:.3f}"
        )

    # ── Parameter handling ───────────────────────────────────────────────

    def _reload_params(self) -> None:
        g = self.get_parameter
        self._enable = g("enable_wall_extrude").value
        self._input_topic = g("input_topic").value
        self._output_topic = g("output_topic").value
        self._output_frame = g("output_frame").value
        self._input_qos_be = g("input_qos_best_effort").value
        self._detect_z_min = g("wall_detect_min_z_m").value
        self._detect_z_max = g("wall_detect_max_z_m").value
        self._col_z_min = g("wall_column_min_z_m").value
        self._col_z_max = g("wall_column_max_z_m").value
        self._xy_cell = g("wall_xy_cell_m").value
        self._z_step = g("wall_extrude_step_m").value
        self._crop_half_xy = g("crop_half_xy_m").value
        self._suppression_topic = g("suppression_topic").value
        self._suppress_radius = g("suppress_radius_m").value

    def _on_params_set(self, params):
        from rcl_interfaces.msg import SetParametersResult
        # Apply every param we know; ignore unknowns
        for p in params:
            if p.name == "enable_wall_extrude":
                self._enable = bool(p.value)
                self.get_logger().info(f"enable_wall_extrude = {self._enable}")
            elif p.name == "wall_detect_min_z_m":
                self._detect_z_min = float(p.value)
            elif p.name == "wall_detect_max_z_m":
                self._detect_z_max = float(p.value)
            elif p.name == "wall_column_min_z_m":
                self._col_z_min = float(p.value)
            elif p.name == "wall_column_max_z_m":
                self._col_z_max = float(p.value)
            elif p.name == "wall_xy_cell_m":
                self._xy_cell = float(p.value)
            elif p.name == "wall_extrude_step_m":
                self._z_step = float(p.value)
            elif p.name == "crop_half_xy_m":
                self._crop_half_xy = float(p.value)
            elif p.name == "suppress_radius_m":
                self._suppress_radius = float(p.value)
        return SetParametersResult(successful=True)

    # ── Callbacks ────────────────────────────────────────────────────────

    def _on_suppression(self, msg: PointCloud2) -> None:
        """Latest suppression cloud — used to skip synthetic points near real observations."""
        pts = self._transform_to_output_frame(msg)
        if pts is None or len(pts) == 0:
            self._suppression_points = None
            return
        self._suppression_points = pts

    def _on_cloud(self, msg: PointCloud2) -> None:
        pts = self._transform_to_output_frame(msg)
        if pts is None or len(pts) == 0:
            return

        # Crop to workspace
        mask = (
            (np.abs(pts[:, 0]) <= self._crop_half_xy)
            & (np.abs(pts[:, 1]) <= self._crop_half_xy)
        )
        pts = pts[mask]
        if len(pts) == 0:
            self._publish_empty(msg.header.stamp)
            return

        if not self._enable:
            # Passthrough: just transform and republish (no extrapolation)
            self._publish_cloud(pts, msg.header.stamp)
            return

        # Wall detection — keep only points in the Z band
        z_mask = (pts[:, 2] >= self._detect_z_min) & (pts[:, 2] <= self._detect_z_max)
        wall_hits = pts[z_mask]

        # Generate synthetic columns
        columns = self._generate_columns(wall_hits)

        # Merge: original points + synthetic columns
        if len(columns) > 0:
            merged = np.vstack([pts, columns])
        else:
            merged = pts

        self._publish_cloud(merged, msg.header.stamp)

    # ── Core logic ───────────────────────────────────────────────────────

    def _generate_columns(self, wall_hits: np.ndarray) -> np.ndarray:
        if len(wall_hits) == 0:
            return np.empty((0, 3), dtype=np.float32)

        # Quantize to 2D XY grid, dedupe cells
        ix = np.floor(wall_hits[:, 0] / self._xy_cell).astype(np.int64)
        iy = np.floor(wall_hits[:, 1] / self._xy_cell).astype(np.int64)
        keys = np.stack([ix, iy], axis=1)
        unique_cells = np.unique(keys, axis=0)

        # Cell centers
        cell_xy = (unique_cells + 0.5) * self._xy_cell

        # Z values for the column
        z_vals = np.arange(
            self._col_z_min, self._col_z_max + 1e-6, self._z_step
        ).astype(np.float32)

        # Cartesian product: (n_cells, n_z, 3)
        n_cells = cell_xy.shape[0]
        n_z = z_vals.shape[0]
        cols = np.empty((n_cells * n_z, 3), dtype=np.float32)
        cols[:, 0] = np.repeat(cell_xy[:, 0], n_z)
        cols[:, 1] = np.repeat(cell_xy[:, 1], n_z)
        cols[:, 2] = np.tile(z_vals, n_cells)

        # Suppression — skip synthetic points near real observations
        if self._suppression_points is not None and self._suppress_radius > 0:
            # Voxel-key-based quick suppression (O(N) per point via hash set)
            r = self._suppress_radius
            # Build a voxel set from suppression points
            sx = np.floor(self._suppression_points[:, 0] / r).astype(np.int64)
            sy = np.floor(self._suppression_points[:, 1] / r).astype(np.int64)
            sz = np.floor(self._suppression_points[:, 2] / r).astype(np.int64)
            suppressed: Set[Tuple[int, int, int]] = set(zip(sx, sy, sz))
            cx = np.floor(cols[:, 0] / r).astype(np.int64)
            cy = np.floor(cols[:, 1] / r).astype(np.int64)
            cz = np.floor(cols[:, 2] / r).astype(np.int64)
            keep = np.array(
                [(x, y, z) not in suppressed for x, y, z in zip(cx, cy, cz)],
                dtype=bool,
            )
            cols = cols[keep]

        return cols

    # ── I/O helpers ──────────────────────────────────────────────────────

    def _transform_to_output_frame(self, msg: PointCloud2) -> Optional[np.ndarray]:
        try:
            trans = self._tf_buffer.lookup_transform(
                self._output_frame,
                msg.header.frame_id,
                rclpy.time.Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.2),
            )
        except TransformException as e:
            self.get_logger().warn(f"TF lookup failed: {e}", throttle_duration_sec=2.0)
            return None

        # Transform as a 4x4 matrix
        q = trans.transform.rotation
        t = trans.transform.translation
        w, x, y, z = q.w, q.x, q.y, q.z
        R = np.array(
            [
                [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
                [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
            ],
            dtype=np.float32,
        )
        T = np.eye(4, dtype=np.float32)
        T[:3, :3] = R
        T[:3, 3] = [t.x, t.y, t.z]

        # Read XYZ from the cloud
        pts_iter = pc2.read_points(
            msg, field_names=("x", "y", "z"), skip_nans=True
        )
        pts = np.array(list(pts_iter), dtype=np.float32)
        if len(pts) == 0:
            return pts

        # Homogeneous transform
        homog = np.hstack([pts, np.ones((pts.shape[0], 1), dtype=np.float32)])
        transformed = (T @ homog.T).T[:, :3]
        return transformed

    def _publish_cloud(self, points: np.ndarray, stamp) -> None:
        fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        header = self._make_header(stamp)
        cloud = pc2.create_cloud(header, fields, points.astype(np.float32))
        self._pub.publish(cloud)

    def _publish_empty(self, stamp) -> None:
        self._publish_cloud(np.empty((0, 3), dtype=np.float32), stamp)

    def _make_header(self, stamp):
        from std_msgs.msg import Header
        h = Header()
        h.stamp = stamp
        h.frame_id = self._output_frame
        return h


def main() -> None:
    rclpy.init()
    node = WallExtrapolationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
