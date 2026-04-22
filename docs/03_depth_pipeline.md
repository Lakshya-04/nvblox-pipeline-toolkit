# 03 — Depth Pipeline

How to get depth data into nvblox from different sensor types.

## What nvblox expects

For each depth input, nvblox needs:

1. **`sensor_msgs/Image`** depth image — `TYPE_16UC1` (millimetres) or `TYPE_32FC1` (metres)
2. **`sensor_msgs/CameraInfo`** with pinhole intrinsics (`K` matrix, `width`, `height`)
3. **TF chain** from the depth frame back to `global_frame` (usually `odom`)

Multi-input configurations are supported in nvblox release-3.1+ — configure per-input topic remaps in the launch.

## RGBD cameras

Easiest case — they publish all three things natively.

### Intel RealSense

```bash
ros2 launch realsense2_camera rs_launch.py enable_depth:=true align_depth.enable:=true
```

Remap nvblox input:
```python
Node(
    package="nvblox_ros",
    executable="nvblox_node",
    remappings=[
        ("depth/image", "/camera/depth/image_rect_raw"),
        ("depth/camera_info", "/camera/depth/camera_info"),
        ("color/image", "/camera/color/image_raw"),
        ("color/camera_info", "/camera/color/camera_info"),
    ],
)
```

### StereoLabs ZED

Similar pattern; ZED wrapper publishes `zed2/depth/depth_registered` + `zed2/depth/camera_info`.

### Orbbec Astra / OAK-D

Any RGBD driver that publishes standard ROS types works out of the box.

## LiDAR — point cloud to structured depth

LiDARs publish `sensor_msgs/PointCloud2`, not depth images. You need a converter that:

1. Projects each point into a virtual pinhole camera's image plane
2. Fills pixel values with range (distance from camera origin)
3. Publishes `sensor_msgs/Image` + `sensor_msgs/CameraInfo`

### Why "structured"?

A random point cloud has no 2D structure — each point just has (x, y, z). nvblox wants a 2D grid (row × col) where pixel position implies a ray direction.

The converter picks a virtual camera frame + FOV, then bins points into that 2D grid. Points falling into the same pixel are resolved by "nearest wins" (closest range).

### Typical settings for an AMR nav LiDAR

For a Livox-style spinning LiDAR mounted horizontally at ~1 m height:

- Virtual camera frame: same as sensor frame
- Image size: `1024 × 64` (or similar — depends on LiDAR beam count)
- FOV: horizontal 360° (panoramic), vertical matching beam spread
- Range: 0.1 m to 10 m (trim to your scene scale)

### Alternative: LiDAR integrator (newer nvblox versions)

nvblox release-3.2+ can integrate point clouds directly (bypassing the conversion). Check your version:

```bash
ros2 param list /nvblox_node | grep lidar
```

If `lidar_params` exist, use that path. Simpler to wire but fewer production deployments.

## Multi-depth fan-in

For N depth sources, launch nvblox with N input remaps:

```yaml
# nvblox_node params
input_depth_topics:
  - "/camera_1/depth/image"
  - "/camera_2/depth/image"
  - "/lidar_1/structured_depth/image"
input_camera_infos:
  - "/camera_1/depth/camera_info"
  - "/camera_2/depth/camera_info"
  - "/lidar_1/structured_depth/camera_info"
```

Each input needs its own TF chain back to `global_frame`. See [05_multi_sensor_sync.md](05_multi_sensor_sync.md) for timing issues.

## QoS considerations

Depth publishers should use `BEST_EFFORT` QoS (depth streams are not critical — dropping a frame is fine). nvblox subscribes with `BEST_EFFORT` by default. If your driver publishes `RELIABLE`, either:

- Reconfigure the driver to `BEST_EFFORT`, OR
- Override nvblox's subscriber QoS via launch params

Mismatched QoS causes silent "no data received" — nvblox will not print an error.

Quick check:
```bash
ros2 topic info /camera/depth/image_rect_raw --verbose
# compare Publishers QoS vs Subscribers QoS
```

## Frame conventions

nvblox expects depth data in **optical frames**: +Z forward, +X right, +Y down (REP 103 optical convention). ROS camera drivers typically publish two frames per camera:

- `camera_link` (robot-frame convention: +X forward)
- `camera_depth_optical_frame` (optical convention)

Use the **optical frame** for nvblox. Most drivers set this as the `header.frame_id` of their depth images automatically.

For LiDAR converters, the converter node chooses the virtual camera frame — pick one and document the orientation convention in your launch.

## Time stamps

All depth messages must have valid `header.stamp` values matching the sensor's capture time. `stamp == 0` causes nvblox to use current ROS time → misalignment with TF → integration holes.

If your driver emits zero stamps (rare but possible with some LiDAR drivers), you need an adapter node that restamps messages with `rclpy.time.Time().to_msg()` based on receive time. Not ideal but functional.

## Output topics

After nvblox integrates depth:

| Topic | Purpose |
|---|---|
| `/nvblox_node/esdf_pointcloud` | ESDF as pointcloud with `distance` field per point |
| `/nvblox_node/mesh` | TSDF mesh for visualization |
| `/nvblox_node/occupancy` | Binary occupancy grid (optional) |
| `/nvblox_node/voxel_grid` | Full voxel grid (large — disable in production) |

Planners consume `esdf_pointcloud`. Visualization uses `mesh`. See [07_planner_integration.md](07_planner_integration.md) for wiring cuMotion.
