# 01 — Concepts

Quick mental model before you wire anything up.

## What nvblox is

[Isaac nvblox](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox) is NVIDIA's GPU-accelerated 3D mapping library. It ingests depth images (+ optional color), builds a TSDF (Truncated Signed Distance Field) in real time, and exposes:

- **TSDF/occupancy grid** — for rendering, visualization
- **ESDF** — for planner collision queries
- **Mesh** — for visualization or export

All running on GPU (CUDA). Fast enough for real-time mapping on Jetson Orin.

## TSDF vs ESDF (briefly)

- **TSDF** (Truncated Signed Distance Field): per-voxel, the distance to the nearest observed surface. "Truncated" meaning only voxels near surfaces are updated. This is what gets built from depth observations.
- **ESDF** (Euclidean Signed Distance Field): per-voxel, the Euclidean distance to the nearest occupied space (positive outside, negative inside). Derived from the TSDF. Planners use this for distance queries.

When cuMotion / NAV2 / any sampling planner asks "is config X colliding?" it queries the ESDF: if the minimum distance at X's sphere centers minus sphere radius > 0, the config is clear.

## nvblox pipeline

```
  depth sensor  ──┐
                  ├─► nvblox_node  ─► ESDF voxel grid (topic: /nvblox_node/voxel_grid)
  color sensor  ──┤                  ├─► mesh (topic: /nvblox_node/mesh)
                  │                  └─► occupancy pointcloud (topic: /nvblox_node/occupancy)
  tf (odom→base) ─┘
```

nvblox needs:

1. **Depth image** (sensor_msgs/Image, encoding `TYPE_16UC1` or `TYPE_32FC1`)
2. **Camera info** (sensor_msgs/CameraInfo) with intrinsics
3. **TF tree** from depth sensor frame back to a fixed reference (`odom` typically)
4. Optional color image for textured mesh

## Where LiDAR fits in

nvblox natively consumes depth images. LiDARs produce point clouds. You have two options:

### Option A: depthmap conversion (recommended for production)

Convert the point cloud to a structured depth image (2D grid where pixel value = range). This is what the 10xCode deployment used and what's in this repo's `src/lidar_to_structured_depth/`. Works with any LiDAR that publishes `sensor_msgs/PointCloud2`.

Benefits:
- Standard nvblox input — no fork required
- Camera-info compatible (simulated pinhole)
- Same time-sync semantics as RGBD

Drawbacks:
- Adds a small CPU/GPU cost for the conversion
- Loses some radial precision (depth quantized to image bit depth)

### Option B: LiDAR integrator

Newer nvblox versions accept LiDAR point clouds directly (check your version's `integrate_pointcloud` support). Less work to wire up, but fewer production deployments of this path.

## Relation to cuMotion

Two flavors of cuMotion collision checking:

| Collision checker | Geometry source | Use case |
|---|---|---|
| `PRIMITIVE` | cuboids, meshes, attached objects (set via API) | Fixed environment, single manipulator cell |
| `VOXEL` | ESDF voxel grid | Real-time mapping, mobile manipulator |

For VOXEL-mode cuMotion, nvblox is the most common ESDF source. Set `read_esdf_world: true` in cuMotion params and subscribe to nvblox's ESDF topic.

See [07_planner_integration.md](07_planner_integration.md) for wiring.

## Key parameters (preview)

| Parameter | Typical value | Impact |
|---|---|---|
| `voxel_size` | 0.05 m | TSDF/ESDF resolution. Smaller = finer but more GPU memory. |
| `max_integration_distance_m` | 5-10 m | Depth range to fuse. Longer = more memory, more outliers. |
| `esdf_slice_bounds` | depends | Subvolume to compute ESDF over. Constrain for speed. |
| `esdf_rate_hz` | 10 | How often to refresh the ESDF. |

Full discussion in [04_esdf_generation.md](04_esdf_generation.md).

## Things that go wrong

- **Bad TF** — depth sensor frames not connected to the fixed frame → nvblox silently fails
- **Time drift** — depth messages and TF timestamps drift apart → integration holes
- **Multi-sensor race** — multiple depth sources without proper sync → corrupted TSDF
- **Stale map on restart** — old voxels from prior session leak into fresh deployment

All covered in [08_debugging.md](08_debugging.md).
