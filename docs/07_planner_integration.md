# 07 — Planner Integration

Wire nvblox's ESDF output into a planner.

## cuMotion

cuMotion has two collision check modes: PRIMITIVE (cuboids + attached objects) and VOXEL (ESDF). For nvblox integration, use VOXEL.

### cumotion_params.yaml additions

```yaml
/**:
  ros__parameters:
    # Collision checker
    collision_checker_type: "VOXEL"
    read_esdf_world: true

    # Where cuMotion reads the ESDF from
    voxel_size: 0.05              # must match nvblox
    grid_center_m: [0.0, 0.0, 0.5] # center of cuMotion's collision grid
    grid_size_m: [2.0, 2.0, 2.0]   # size of the grid (must fit the workspace)

    publish_curobo_world_as_voxels: true  # optional: RViz visualization
```

### Topic wiring

cuMotion subscribes to the ESDF from nvblox. The topic name depends on nvblox's version. Check:

```bash
ros2 topic list | grep -i esdf
# usually /nvblox_node/esdf_pointcloud or /nvblox_node/voxel_grid
```

Match this in cumotion_params or via a remap:

```python
Node(
    package="isaac_ros_cumotion",
    executable="cumotion_planner_node",
    remappings=[
        ("/world/esdf_pointcloud", "/nvblox_node/esdf_pointcloud"),
    ],
)
```

### ESDF timing

On startup cuMotion waits for the ESDF topic to publish before accepting plan requests. Symptoms if ESDF never arrives:
- Planning returns `COLLISION_CHECKING_UNAVAILABLE`
- Logs say "waiting for ESDF"

Fix: ensure nvblox is publishing by the time cuMotion starts (use `TimerAction` to delay cuMotion, or have cuMotion retry — the OMPL fallback pattern in the [cumotion-deployment-toolkit](https://github.com/Lakshya-04/cumotion-deployment-toolkit) catches this error code and falls back to OMPL+SRDF until ESDF is ready).

### Coordinate frames

nvblox stores voxels in the `fixed_frame` (typically `odom`). cuMotion's collision grid is also in some world frame (its own internal). Make sure the frames match — if nvblox is in `odom` but cuMotion's grid center is in `base_link`, you get misaligned collision queries.

Recommend: set both to use `odom` (or whatever's stable for your robot).

## NAV2

NAV2's costmaps can consume nvblox output too. Use the `nvblox_costmap_layer` if available, or convert ESDF to a 2D costmap via a plugin.

(Not covered in detail here — see NAV2 docs.)

## Custom planners (sampling-based, etc.)

For any planner that wants ESDF queries:

1. Subscribe to `/nvblox_node/esdf_pointcloud` (voxel point cloud with `distance` field per point)
2. Build a KD-tree or voxel grid client-side
3. Query: for a point P, find nearest voxel centroid, read its distance value

Or use nvblox's `distance_query` service if available in your version.

## Frame sizing and memory

cuMotion's collision grid has fixed size. If the robot moves through a large area, the grid needs to:

- Be large enough to cover the current workspace
- Recenter as the robot moves

Two strategies:

### Static grid, large coverage

```yaml
grid_center_m: [0.0, 0.0, 1.0]
grid_size_m: [4.0, 4.0, 3.0]
```

Covers a 4m×4m×3m volume centered on the robot's typical position. Costs more GPU memory but simpler to reason about.

### Dynamic grid, follow the robot

Update `grid_center_m` periodically to track the robot's base. More efficient but adds a control loop to manage.

Start with static. Only optimize to dynamic if memory is tight.

## Topic health checks

```bash
# Is nvblox publishing ESDF?
ros2 topic hz /nvblox_node/esdf_pointcloud

# Is the point cloud non-empty?
ros2 topic echo /nvblox_node/esdf_pointcloud --once | head -20

# Is cuMotion consuming it?
ros2 run cumotion_debug check_esdf_subscription   # (hypothetical; check node introspection)
```

See `scripts/check_esdf_health.py` for a one-liner sanity check.
