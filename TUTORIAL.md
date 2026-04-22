# Quickstart Tutorial

Get nvblox producing an ESDF from a depth sensor in ~10 minutes.

## Prereqs

- ROS 2 Humble installed
- `isaac_ros_nvblox` built (see [`docs/02_setup.md`](docs/02_setup.md))
- A depth source (RealSense RGBD camera is easiest; LiDAR works too with the `wall_extrapolation_node` or a structured-depth converter)

## Step 1 — Clone

```bash
git clone https://github.com/Lakshya-04/nvblox-pipeline-toolkit.git ~/nvblox-pipeline-toolkit
cd ~/nvblox-pipeline-toolkit
```

## Step 2 — Adapt the launch file

Copy [`launch/perception_esdf.launch.py`](launch/perception_esdf.launch.py) into your own ROS 2 package (or run it directly). Update the `remappings` to match your sensor's topics.

Minimal edit for a RealSense camera at `/camera/depth/...`:

```python
remappings=[
    ("depth/image", "/camera/depth/image_rect_raw"),
    ("depth/camera_info", "/camera/depth/camera_info"),
    ("color/image", "/camera/color/image_raw"),
    ("color/camera_info", "/camera/color/camera_info"),
]
```

## Step 3 — Run

Terminal 1 — your depth source:
```bash
ros2 launch realsense2_camera rs_launch.py enable_depth:=true align_depth.enable:=true
```

Terminal 2 — nvblox:
```bash
ros2 launch $PWD/launch/perception_esdf.launch.py
```

Terminal 3 — verify:
```bash
ros2 topic hz /nvblox_node/esdf_pointcloud   # should be ~10 Hz
ros2 topic echo /nvblox_node/esdf_pointcloud --once | head -10
```

## Step 4 — Visualize in RViz

```bash
rviz2
```

- Fixed frame: `odom`
- Add a `PointCloud2` display on `/nvblox_node/esdf_pointcloud`, color by `distance`
- Add a `MarkerArray` display on `/nvblox_node/mesh` for the reconstructed geometry

Move the camera around the scene — you should see the ESDF fill in.

## Step 5 — Use with a LiDAR (optional)

If you have a LiDAR instead of an RGBD camera, use the wall extrapolation node to feed nvblox with structured depth / point cloud:

```bash
ros2 launch $PWD/launch/wall_extrapolation.launch.py \
    input_topic:=/lidar_front/points \
    output_topic:=/wall_extrapolated/points \
    enable_wall_extrude:=true
```

Then remap nvblox to read from `/wall_extrapolated/points` (current nvblox versions support point cloud input directly via `integrate_pointcloud: true` — check your version).

## Step 6 — Integrate with a planner

cuMotion:
```yaml
# cumotion_params.yaml additions
collision_checker_type: "VOXEL"
read_esdf_world: true
voxel_size: 0.05   # MUST match nvblox voxel_size
```

See [`docs/07_planner_integration.md`](docs/07_planner_integration.md) for full wiring.

## Step 7 — Map lifecycle

When the robot docks or moves to a new area, clear the map explicitly (don't rely on decay alone):

```bash
ros2 service call /nvblox_node/load_map nvblox_msgs/srv/FilePath "{file_path: ''}"
```

Wire this into your state machine / BT / mission layer. See [`docs/06_map_persistence.md`](docs/06_map_persistence.md).

## Troubleshooting

If any step silently produces nothing, see [`docs/08_debugging.md`](docs/08_debugging.md).

## Next steps

- Multi-sensor fan-in: [`docs/05_multi_sensor_sync.md`](docs/05_multi_sensor_sync.md) (avoid the race condition that corrupts the TSDF)
- Wall extrapolation for sparse LiDARs: [`docs/09_wall_extrapolation.md`](docs/09_wall_extrapolation.md)
- Full planner integration: [`docs/07_planner_integration.md`](docs/07_planner_integration.md)
