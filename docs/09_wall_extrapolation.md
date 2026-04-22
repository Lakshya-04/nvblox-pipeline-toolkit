# 09 — Wall Extrapolation (Column Projection)

When LiDAR beams only hit a wall at a few Z values, the resulting TSDF has gaps and cuMotion sees phantom "passable" regions between the hits. Wall extrapolation fixes this by projecting detected wall points into a 2D XY grid and generating synthetic full-height columns at each occupied cell.

This is **the single biggest trick** for reliable wall-vs-arm collision when your LiDAR is sparse (spinning LiDARs with a few beams, or a 2D-on-tilting-mount setup).

## The problem

A nav LiDAR sweeping horizontally at 1m height gives you:

```
            observed points
      ┌──• wall • • wall • • •─┐      1.0m
      │                         │
      │    (empty space in      │
      │     the TSDF — the      │
      │     arm thinks it       │
      │     can pass here)      │
      │                         │
      └─────────────────────────┘      0.0m (floor)
```

The TSDF records "wall present at z=1.0m" but free space everywhere else. An arm planner (cuMotion) sees the 0-0.9m band as passable and happily plans through walls.

## The fix

1. **Detect wall hits** in a Z band that excludes floor/ceiling returns (`wall_detect_min_z` to `wall_detect_max_z`)
2. **Quantize hits** to a 2D XY grid (matching nvblox's voxel resolution)
3. **Generate a vertical column** at every occupied cell, spanning floor to ceiling (`wall_column_min_z` to `wall_column_max_z`)
4. **Inject these synthetic points** into the depth pipeline alongside real sensor data

Result: walls appear as full floor-to-ceiling obstacles in the TSDF, not just at the observation height.

```
            after extrapolation
      ┌──• wall • • wall • • •─┐      1.0m
      │    ║        ║    ║    │      ← synthetic columns
      │    ║        ║    ║    │
      │    ║        ║    ║    │
      │    ║        ║    ║    │
      │    ║        ║    ║    │
      └─────────────────────────┘      0.0m
```

## Why not just raise the LiDAR and spin faster?

Practical reasons:
- Mechanical: LiDAR height is fixed by your robot geometry
- Coverage: even a faster spin won't hit every XY cell if walls are close and the beam spread is narrow
- Cost: more LiDARs = more hardware, more sync complexity
- The extrapolation trick costs a few ms of CPU and zero hardware

## Suppression: avoid double-counting

If you have a second sensor (a manipulator-mounted LiDAR, a depth camera on the arm) that already observes parts of the wall, you don't want the synthetic columns to duplicate those hits. The algorithm supports suppression:

- Build a voxel set from the "primary" sensor's observations
- When generating synthetic column points, skip any that land in an already-observed voxel (within `suppression_radius`)

This prevents the extrapolation from overriding real sensor data with potentially-wrong synthetic data in regions that are already known.

## Configuration parameters

| Param | Typical | Purpose |
|---|---|---|
| `enable_wall_extrude` | `true` for nav-LiDAR workflows | Toggle on/off |
| `wall_detect_min_z_m` | 0.15 | Lower bound of "wall zone" (exclude floor) |
| `wall_detect_max_z_m` | 3.5 | Upper bound (exclude ceiling) |
| `wall_column_min_z_m` | 0.075 | Bottom of generated column |
| `wall_column_max_z_m` | 2.5 | Top of generated column |
| `wall_xy_cell_m` | 0.05 | XY grid size (match nvblox voxel_size) |
| `wall_extrude_step_m` | 0.05 | Z spacing of generated points |
| `wall_extrude_suppress_radius_m` | 0.1 | Radius around primary sensor hits to skip |

## When to enable

**Yes, enable:**
- Mobile base with a single horizontal nav LiDAR
- Sparse LiDAR beam count (<16 channels)
- Walls are a primary collision target
- The manipulator workspace extends close to walls

**No, skip:**
- Rich RGBD camera coverage (walls already fully mapped)
- Dense LiDAR (Livox mid-70, Ouster OS1-128) with vertical FOV covering full robot workspace
- Non-vertical obstacles (e.g. overhead pipes — columns don't make sense)

## Implementation

This repo provides a generic ROS 2 Python node: `src/wall_extrapolation_node/`. Drop into your pipeline between the LiDAR driver and nvblox.

Toggle at runtime:
```bash
ros2 param set /wall_extrapolation_node enable_wall_extrude false
```

For higher performance, port to C++ (the 10xCode production version handles 30 Hz point clouds easily). Python is fine for prototyping but may lag at higher rates.

## Validation

Visual check:
1. Enable the synthetic column publisher (publishes to `/nvblox/wall_extrude_debug`)
2. Drive the robot near a wall
3. RViz: compare the raw LiDAR cloud vs the synthetic column cloud
4. Expected: columns appear as a grid of vertical line segments exactly where wall points are hit

Collision check:
1. Generate a planning request that would pass through a wall between observed LiDAR heights
2. With extrapolation off: cuMotion plans successfully (bad — would clip wall)
3. With extrapolation on: cuMotion reports collision or plans around it (correct)
