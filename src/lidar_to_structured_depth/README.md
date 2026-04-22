# lidar_to_structured_depth

Converts N LiDAR `sensor_msgs/PointCloud2` streams into a structured depth image for nvblox.

## Two implementations

| | C++ (`lidar_to_structured_depth_node`) | Python (`lidar_to_structured_depth_node.py`) |
|---|---|---|
| Performance | ~2-5 ms per frame | ~20-40 ms per frame |
| Use for | Production / high-rate LiDARs | Prototyping, debugging, low-rate sensors |
| Build | `colcon build --packages-select lidar_to_structured_depth` | No build — just run |
| Install | via CMake, standard `ros2 run` | via CMake (installed alongside C++) |

Both implement the same algorithm and subscribe to the same topics. Pick based on your performance budget.

## Running

```bash
# C++ (recommended for production)
ros2 run lidar_to_structured_depth lidar_to_structured_depth_node \
    --ros-args --params-file <path>/config/lidar_to_structured_depth.yaml

# Python (simpler, easier to modify)
ros2 run lidar_to_structured_depth lidar_to_structured_depth_node.py \
    --ros-args --params-file <path>/config/lidar_to_structured_depth.yaml
```

## Building

The package is a standard ROS 2 `ament_cmake` package:

```bash
cd ~/ros2_ws/src
cp -r <nvblox-pipeline-toolkit>/src/lidar_to_structured_depth .
cd ~/ros2_ws
colcon build --packages-select lidar_to_structured_depth
source install/setup.bash
```

## Algorithm

1. Subscribe to each input topic (`input_topics` param — list).
2. Transform each cloud into `output_frame` (via TF).
3. Apply range, elevation, and body-mask filters.
4. Only publish once ALL configured inputs have produced at least one frame (avoids the multi-sensor race condition — see [`../../docs/05_multi_sensor_sync.md`](../../docs/05_multi_sensor_sync.md)).
5. For each point, compute (azimuth, elevation, range) in `output_frame`.
6. Project into a virtual pinhole camera (configured by `h_fov_deg`, `v_fov_deg`, `image_width`, `image_height`).
7. Publish `sensor_msgs/Image` (32FC1, metres) + `sensor_msgs/CameraInfo` for nvblox to consume.

## Configuration

See [`../../config/lidar_to_structured_depth.yaml`](../../config/lidar_to_structured_depth.yaml) for an annotated parameter list.
