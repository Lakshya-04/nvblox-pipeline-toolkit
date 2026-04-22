# nvblox Pipeline Toolkit

Practical guide + tooling for running NVIDIA Isaac nvblox (GPU-accelerated 3D mapping + ESDF) on a real robot. Distilled from production deployments.

Companion to [cumotion-deployment-toolkit](https://github.com/Lakshya-04/cumotion-deployment-toolkit) — nvblox's ESDF output is how cuMotion sees the environment. These two stacks together give you a full GPU-accelerated perception + planning system.

## What is this

nvblox builds a TSDF (Truncated Signed Distance Field) from depth sensors and derives an ESDF (Euclidean SDF) for collision queries. cuMotion, NAV2, and other planners consume the ESDF to plan around real-world obstacles.

Out-of-the-box nvblox works well with RGBD cameras. In production you also need:

- **LiDAR support** (common for AMRs) — convert point clouds to structured depth
- **Multi-sensor time sync** (racing sensors cause bad TSDF)
- **Explicit map lifecycle** (when to clear, when to persist across dock cycles)
- **Integration with a planner** (topic wiring, coordinate frames)

This repo covers all of that.

## When to use nvblox

- GPU-accelerated TSDF/ESDF generation (Jetson Orin, desktop GPU)
- Real-time environment mapping from depth sensors
- Feeding collision geometry into cuMotion, NAV2, or custom planners
- 3D obstacle avoidance for mobile manipulators

## When NOT to use nvblox

- CPU-only systems (fall back to OctoMap, voxblox)
- Static environment mapping with offline SfM (use Open3D, COLMAP)
- Purely 2D navigation (costmap_2d is simpler)

## Guide index

| | |
|---|---|
| [01 Concepts](docs/01_concepts.md) | TSDF, ESDF, what each gives you |
| [02 Setup](docs/02_setup.md) | Install isaac_ros_nvblox, CUDA deps |
| [03 Depth pipeline](docs/03_depth_pipeline.md) | RGBD cameras, LiDAR → structured depth |
| [04 ESDF generation](docs/04_esdf_generation.md) | Parameters, voxel sizes, frame choices |
| [05 Multi-sensor sync](docs/05_multi_sensor_sync.md) | Time sync race conditions and fixes |
| [06 Map persistence](docs/06_map_persistence.md) | When to clear, load, save maps |
| [07 Planner integration](docs/07_planner_integration.md) | Wiring ESDF into cuMotion / NAV2 |
| [08 Debugging](docs/08_debugging.md) | Common failures and fixes |

## Tools

| Path | Purpose |
|---|---|
| `src/lidar_to_structured_depth/` | ROS 2 C++ node: PointCloud2 → structured depth image for nvblox |
| `scripts/trigger_map_capture.py` | Clear map + start fresh capture on a trigger (e.g. dock arrival) |
| `scripts/check_esdf_health.py` | Verify ESDF is populating; common-issue diagnosis |
| `scripts/esdf_to_marker.py` | Visualize ESDF as voxel markers in RViz |

## Templates

- `launch/nvblox_container.launch.py` — composable component container
- `launch/perception_esdf.launch.py` — full perception pipeline (depth sources → nvblox → ESDF publisher)
- `config/nvblox_esdf.yaml` — annotated ESDF parameters
- `config/perception_params.yaml` — sensor topic wiring

## Examples

- `examples/rgbd_camera/` — RealSense-style single-camera setup
- `examples/multi_lidar/` — multiple LiDAR setup with sync handling

## License

MIT.
