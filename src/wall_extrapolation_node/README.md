# wall_extrapolation_node

Generate synthetic vertical columns from sparse LiDAR wall hits so nvblox builds full-height wall obstacles in the TSDF.

## Two implementations

| | C++ (`wall_extrapolation_node`) | Python (`wall_extrapolation_node.py`) |
|---|---|---|
| Performance | ~1-3 ms per frame | ~15-30 ms per frame |
| Use for | Production / high-rate LiDARs | Prototyping, debugging |
| Runtime toggle | `ros2 param set ... enable_wall_extrude true/false` (both) | Same |

## Running

```bash
# C++
ros2 run wall_extrapolation_node wall_extrapolation_node \
    --ros-args --params-file <path>/config/wall_extrapolation.yaml

# Python
ros2 run wall_extrapolation_node wall_extrapolation_node.py \
    --ros-args --params-file <path>/config/wall_extrapolation.yaml

# Toggle at runtime
ros2 param set /wall_extrapolation_node enable_wall_extrude false
```

## Building

```bash
colcon build --packages-select wall_extrapolation_node
source install/setup.bash
```

## Algorithm

See [`../../docs/09_wall_extrapolation.md`](../../docs/09_wall_extrapolation.md) for the full rationale. Quick summary:

1. Read a LiDAR `PointCloud2`.
2. Filter to the "wall zone" Z band (`wall_detect_min_z_m` to `wall_detect_max_z_m`) to exclude floor/ceiling.
3. Quantize hits to a 2D XY grid (`wall_xy_cell_m`, typically matching nvblox voxel size).
4. Generate a synthetic vertical column at each occupied cell, spanning `wall_column_min_z_m` to `wall_column_max_z_m`, at `wall_extrude_step_m` resolution.
5. Skip synthetic points near a suppression cloud (e.g. an arm-mounted LiDAR that already observes the region directly).
6. Publish the merged (real + synthetic) cloud.

## Configuration

See [`../../config/wall_extrapolation.yaml`](../../config/wall_extrapolation.yaml).
