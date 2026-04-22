# 06 — Map Persistence & Lifecycle

When to clear the nvblox map, when to save it, and why you should NOT rely on voxel decay alone to forget old data.

## The decay-only anti-pattern

nvblox has a voxel decay mechanism: voxels gradually lose confidence over time if not re-observed. In theory, a robot that moves to a new area will naturally "forget" the old area because new observations dominate.

In practice this **does not work reliably**:

- Decay rates that are fast enough to forget the old area corrupt nearby real obstacles under dynamic scenes
- Stationary robots build up stale voxels from transient occluders (people walking through)
- Transient sensor noise accumulates in rarely-observed regions
- Across dock / charging cycles, voxels from the prior shift leak into the next

Result: planners see ghost obstacles that aren't there, or miss real ones because a stale "clear" voxel overrides a new "occupied" observation.

## The fix: explicit map lifecycle

Clear the nvblox map **deterministically** on state transitions you control:

```
robot powered on          → load empty map
robot docks               → clear and start fresh
robot arrives at new area → clear and start fresh  
robot finishes task       → optionally save map for offline analysis
```

Implementation: use nvblox's `/load_map` service (or `/clear_map` in newer versions).

## Service-based clearing

```python
from nvblox_msgs.srv import FilePath     # version-specific; check your nvblox

client = node.create_client(FilePath, "/nvblox_node/load_map")
req = FilePath.Request()
req.file_path = ""    # empty string = load empty map (clear)

future = client.call_async(req)
rclpy.spin_until_future_complete(node, future)
```

Call this on the transition event. In practice, wire it into your state machine or BT action.

## Capture orchestration pattern

A typical "scan the new area before planning" sequence:

1. Arrive at new area
2. **Clear map** via `/load_map`
3. Move through a canned capture trajectory (pan camera / head)
4. Wait until nvblox has processed enough frames (monitor `/nvblox_node/voxel_grid` count or time-based)
5. Freeze the map (optionally — stop integrating new frames) via `/set_integration_enabled`
6. Hand off to the planner — it now has a fresh, complete map

See `scripts/trigger_map_capture.py` for a generic implementation.

## Don't confuse decay with clearing

Use decay for:
- Slow forgetting of sparsely-observed regions
- Dynamic obstacle handling at 1-10 Hz timescales

Use explicit clearing for:
- Session boundaries (dock cycles, area transitions)
- Prior-state contamination (restarts, crashes)
- "Start fresh" user actions

Both are valid; they solve different problems.

## Saving maps for offline analysis

nvblox supports saving via `/save_map`:

```python
req.file_path = "/tmp/map_20260422.nvblx"
```

Output is a binary serialization of the TSDF. Can be loaded back with `/load_map` (non-empty path). Useful for:

- Debugging: reproduce a planning failure with the exact map state
- A/B testing: same map, different planner configs
- Visualization offline

Not a substitute for fresh capture in production runs.

## Frame choice

All TSDF voxels are stored in the `fixed_frame` (typically `odom`). Map dies when `odom → base` drifts substantially. If your robot has a persistent world frame (e.g. `map` from AMCL), you can set `fixed_frame: map` — but then map coverage depends on localization quality.

Recommendation: `fixed_frame: odom` for short missions (<10 min), `fixed_frame: map` for long missions with reliable localization. Clear on session boundary regardless.

## Testing the lifecycle

Quick regression test for map clearing:

1. Drive through area A — nvblox should show obstacles there
2. Call `/load_map` with empty path
3. Check the ESDF / voxel count — should be near-zero
4. Drive through area B — only area B obstacles should appear in ESDF

If area A obstacles linger, the clear didn't take effect (check service response, nvblox logs).
