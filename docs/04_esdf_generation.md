# 04 — ESDF Generation

How nvblox builds the ESDF from TSDF, and how to configure it for your use case.

## TSDF → ESDF pipeline

```
    depth observations ──► TSDF (voxelized signed distance)
                              │
                              ▼
                           ESDF (euclidean signed distance, derived periodically)
                              │
                              ▼
                           ESDF topic (cuMotion / NAV2 / custom planner subscribes)
```

nvblox computes the ESDF asynchronously at `esdf_rate_hz`. A Z-slice of the ESDF can be extracted for 2D planning, or the full 3D ESDF for cuMotion.

## Key parameters

### Voxel resolution

```yaml
voxel_size: 0.05    # metres
```

Smaller voxels → finer obstacle detection but more GPU memory. The scaling is cubic for 3D ESDF — halving the voxel size = 8x the memory.

| Use case | voxel_size |
|---|---|
| Mobile manipulator, tight workspace | 0.03 m |
| General-purpose mobile manipulator | 0.05 m (default) |
| Large-area mapping only | 0.08-0.10 m |

Tip: the voxel size also determines the granularity cuMotion can see. If your arm's finest feature is a 2 cm cable clip, a 5 cm voxel means you won't detect collisions from it precisely.

### Integration distance

```yaml
max_integration_distance_m: 5.0
max_tsdf_update_distance_m: 5.0
```

Depth readings beyond this distance are discarded during TSDF integration. Trade-offs:

- Longer → more far obstacles detected but more memory, more outliers, noise from sensor tails
- Shorter → cleaner TSDF but blind spots in the ESDF at range

For typical room-scale mobile manipulation, 5 m is a good default. Raise to 10 m if you need early obstacle detection for navigation.

### ESDF compute rate

```yaml
esdf_rate_hz: 10.0
```

How often the ESDF is re-derived from the TSDF. Higher rate → fresher obstacle data for planners, more GPU cost. Match to your planning loop rate.

### ESDF subvolume (2D slicing)

For 2D navigation, extract a height slice:

```yaml
esdf_mode: 2d
esdf_slice_min_height: 0.1     # m above ground
esdf_slice_max_height: 2.0
esdf_slice_height: 0.5         # single slice height for 2D
```

For 3D manipulation, compute the full 3D ESDF:

```yaml
esdf_mode: 3d
# subvolume bounds relative to the robot / global frame
```

3D ESDF is more GPU-intensive but necessary for arm planning. 2D slicing suffices for base-only navigation.

### TSDF truncation distance

```yaml
tsdf_truncation_distance_vox: 4.0
```

How far (in voxel-widths) the TSDF stores signed distance data. Larger → more accurate surface reconstruction but more memory. 4-6 is standard.

### Free space carving

```yaml
free_space_carving: true
```

When true, rays from the sensor to the measured hit mark the intermediate voxels as free. Critical for dynamic environments — without it, once a voxel is marked "occupied", it stays that way even if the sensor sees through the space later.

Enable for mobile robots. Disable for static-scene mapping where you want to preserve initial estimates.

### Decay

```yaml
decay_tsdf_factor: 0.9        # 0.0 = no decay, 1.0 = full
decay_integration_distance_m: -1.0   # -1 disables distance-based decay
```

Voxels gradually lose confidence over time if unobserved. See [06_map_persistence.md](06_map_persistence.md) — decay is a weak tool for session boundaries; prefer explicit clearing.

## Memory budget

Roughly:
- TSDF memory ≈ 0.5 MB per cubic metre at 5 cm voxel size
- ESDF memory ≈ same order of magnitude (varies by sparseness)

For a 4×4×3 m workspace at 5 cm voxels: ~25 MB TSDF + ~25 MB ESDF = ~50 MB GPU. Comfortable on any modern GPU.

For a 20×20×3 m warehouse mapping: ~300 MB × 2 = ~600 MB. Still fine on desktop/Orin but don't combine with other heavy GPU workloads.

Watch `nvidia-smi` on deployment; drift up over time indicates a leak or fragmentation — restart nvblox periodically if it grows unbounded.

## ESDF topic output

nvblox publishes ESDF as a `sensor_msgs/PointCloud2` with a `distance` field:

```bash
ros2 topic echo /nvblox_node/esdf_pointcloud --once | head -30
```

Each point: (x, y, z, distance). `distance > 0` means that voxel is free space; the value is the Euclidean distance to the nearest occupied voxel. Negative distances are inside obstacles (rare with free-space carving on).

Planners that consume ESDF iterate the point cloud, spatially index it (KD-tree or voxel lookup), and query distances at query points.

## Tuning loop

1. Pick `voxel_size` based on your collision granularity needs
2. Set `max_integration_distance_m` to your sensing range
3. Set `esdf_rate_hz` to match your planner's rate
4. Deploy; check `nvidia-smi` memory usage and ESDF publish rate
5. If memory-tight: decrease voxel range (subvolume) or increase voxel size
6. If stale data: increase `esdf_rate_hz`
7. If phantom obstacles from dynamic scenes: enable `free_space_carving`

See [`config/nvblox_esdf.yaml`](../config/nvblox_esdf.yaml) for an annotated template.
