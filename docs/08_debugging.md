# 08 — Debugging

Common nvblox issues and how to diagnose them.

## Triage

| Symptom | Likely cause | Section |
|---|---|---|
| `/nvblox_node/esdf_pointcloud` is silent | No depth data reaching nvblox | [ESDF silent](#esdf-silent-on-a-running-nvblox) |
| ESDF updates but has holes in the map | Multi-sensor race or TF timing | [Missing obstacles](#missing-obstacles-in-esdf) |
| Phantom obstacles that aren't physical | Stale TSDF, bad TF, decay too slow | [Phantom obstacles](#phantom-obstacles) |
| nvblox consumes GPU memory unbounded | Fragmentation, wrong subvolume | [Memory leak](#gpu-memory-climbs-over-time) |
| cuMotion reports `COLLISION_CHECKING_UNAVAILABLE` | ESDF topic not reaching cuMotion | [ESDF not wired to cuMotion](#esdf-not-wired-to-cumotion) |
| nvblox node crashes on startup | CUDA / driver / compile mismatch | [Startup crash](#nvblox-crashes-at-startup) |
| "No transform from X to Y" | Missing TF link | [TF gaps](#tf-gaps) |

---

## ESDF silent on a running nvblox

Check whether depth is arriving at nvblox:

```bash
ros2 topic hz /camera/depth/image_rect_raw   # your depth source
ros2 topic hz /nvblox_node/esdf_pointcloud   # should be ~= esdf_rate_hz
```

If the depth source is live but ESDF is silent, likely causes:

1. **Topic name mismatch** — nvblox's remap doesn't match your depth driver's output.
   Check with: `ros2 topic info /nvblox_node/depth/image --verbose`
   Fix: update the remapping in your launch file.

2. **QoS mismatch** — depth publisher uses `RELIABLE`, nvblox uses `BEST_EFFORT` (or vice versa). The subscription doesn't bind.
   Check: `ros2 topic info <depth_topic> --verbose` — compare pub/sub QoS.
   Fix: reconfigure one side to match.

3. **`camera_info` missing** — nvblox needs intrinsics. Some drivers publish depth but forget the matching CameraInfo.
   Check: `ros2 topic hz /nvblox_node/depth/camera_info`
   Fix: launch a `camera_info_manager` node or patch the driver.

4. **TF chain broken** — nvblox silently drops frames when it can't look up the transform from the depth frame to the global frame.
   Check: `ros2 run tf2_ros tf2_echo <global_frame> <depth_frame>`
   Fix: see [TF gaps](#tf-gaps).

---

## Missing obstacles in ESDF

### Multi-sensor race

If multi-sensor and one sensor publishes before others are ready, nvblox commits a partial frame to TSDF as ground truth and carves out real obstacles. See [05_multi_sensor_sync.md](05_multi_sensor_sync.md).

Fix: per-sensor ready tracking in your depth merger / converter. Only publish depth to nvblox once ALL configured sensors have produced at least one frame.

### TF timing

Depth frame is stamped at sensor capture time. nvblox looks up TF at that stamp. If your TF tree is lagging (odom frame updated at 20 Hz but depth at 30 Hz), some depth frames arrive before their TF is valid → dropped.

Fix: increase TF buffer duration (`tf2_ros.Buffer(cache_time=Duration(seconds=5.0))`) or slow the depth rate.

### Depth outside integration range

Points beyond `max_integration_distance_m` are discarded. Check your config against your scene scale.

### Carving too aggressive

With `free_space_carving: true`, the ray from sensor to hit carves intermediate voxels as free. If a real obstacle is on that ray but the sensor happens to see past it (e.g. glass, transparent objects), the obstacle gets wiped.

Fix: reduce reflectance issues in the environment, or implement a sensor filter that discards rays through known-transparent regions.

---

## Phantom obstacles

Obstacles in the ESDF that aren't physically there. Common causes:

### Stale voxels from prior sessions

If you restart nvblox but the TSDF persists (or never explicitly clear), old observations linger. See [06_map_persistence.md](06_map_persistence.md).

Fix: explicit `/load_map` with empty path at session boundaries.

### Decay too slow

Default `decay_tsdf_factor: 0.9` means voxels lose confidence slowly. In dynamic scenes, moved obstacles leave ghosts for many seconds.

Fix: increase decay (closer to 1.0 minus the factor means faster decay), or use explicit clearing instead of relying on decay.

### TF drift

If `odom → base` drifts (dead-reckoning error), nvblox's stored voxels drift relative to the world. Obstacles smear / duplicate in the ESDF.

Fix: use a more stable fixed frame (`map` from AMCL) or clear periodically.

### Sensor noise

Sparse or noisy LiDAR gives false positives. Without good carving or decay, these accumulate.

Fix: enable `free_space_carving`, tune sensor cutoff (discard low-confidence returns upstream of nvblox).

---

## GPU memory climbs over time

Not usually a true leak — more commonly memory fragmentation from long sessions or map growth outside the subvolume.

Diagnose:
```bash
nvidia-smi --query-compute-apps=pid,used_memory --format=csv
# Watch nvblox's entry over hours; if it grows without bound, fragmentation
```

Mitigations:
- Periodic restart of nvblox_node (acceptable cost: ~30s warmup)
- Bound the subvolume: set `esdf_slice_bounds` to a reasonable range, not unbounded
- `export PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True` (helps in some setups)
- Disable debug outputs (`publish_occupancy: false`, `publish_voxel_grid: false`) — these publish large messages

---

## ESDF not wired to cuMotion

cuMotion reports `COLLISION_CHECKING_UNAVAILABLE` (code `-18`).

Check topic name:
```bash
ros2 topic list | grep -E "esdf|voxel"
# cuMotion might subscribe to /world/esdf_pointcloud or similar — varies by config
```

Check cuMotion's subscription:
```bash
ros2 node info /cumotion_planner | grep -A 5 Subscriptions
```

If cuMotion is subscribing to a different topic than nvblox is publishing, add a remap in the cuMotion launch.

---

## nvblox crashes at startup

Typically a CUDA / driver / compile mismatch.

Check driver version:
```bash
nvidia-smi   # look for "Driver Version:"
```

Check CUDA toolkit version (the one `isaac_ros_nvblox` was built against):
```bash
nvcc --version
ls /usr/local/cuda-*/version.txt
```

If driver < toolkit, upgrade the driver. If toolkit is ancient, reinstall `isaac_ros_nvblox` with the matching toolkit.

For Jetson: ensure JetPack version matches the nvblox release. `release-3.2` targets JetPack 6.x.

---

## TF gaps

nvblox drops depth frames when `global_frame → depth_frame` transform is missing.

Confirm the chain is complete:
```bash
ros2 run tf2_tools view_frames
evince frames.pdf
```

Look for:
- Is `global_frame` (usually `odom`) in the tree?
- Does `depth_frame` connect to it (via `base_link`, sensor mount, etc.)?
- Are all joints publishing TF (robot_state_publisher running)?

Common breaks:
- robot_state_publisher not started or wrong URDF
- Static TFs missing for sensors (use `static_transform_publisher` in your launch)
- `use_sim_time` mismatch — nvblox expects wall-clock time but your TF is in sim time

---

## Other tools

```bash
# Verify ESDF is non-empty
python scripts/check_esdf_health.py

# Visualize ESDF as voxel markers in RViz
python scripts/esdf_to_marker.py
```
