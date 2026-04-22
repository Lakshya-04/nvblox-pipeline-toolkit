# 05 — Multi-Sensor Sync

Racing sensor pipelines corrupt the TSDF. Here's the bug to avoid and the pattern that fixes it.

## The race condition

Typical multi-LiDAR setup:
- N LiDARs publishing `PointCloud2` at ~10 Hz each
- A `lidar_to_structured_depth` converter that subscribes to all of them
- Converter publishes a merged / multiplexed depth image to nvblox

The naive converter:

```python
class Converter(Node):
    def __init__(self):
        self._got_data = False
        for topic in self._lidar_topics:
            self.create_subscription(PointCloud2, topic, self._on_cloud, 10)

    def _on_cloud(self, msg):
        self._got_data = True   # WRONG
        self._publish_depth(msg)
```

Problem: `_got_data` flips true on the FIRST LiDAR's message, not all. The first `_publish_depth` runs with only 1/N sensors integrated — nvblox sees a half-covered depth image, commits it to TSDF as ground truth, and carves out real obstacles that no LiDAR has seen yet.

Result: 10-30% of obstacles missing from the ESDF, intermittently. Hardest class of bug to debug because it's sensor-startup-order dependent.

## The fix: per-sensor ready tracking

```python
class Converter(Node):
    def __init__(self):
        self._sensor_ready = {topic: False for topic in self._lidar_topics}
        for topic in self._lidar_topics:
            self.create_subscription(
                PointCloud2, topic,
                lambda m, t=topic: self._on_cloud(m, t),
                10,
            )

    def _on_cloud(self, msg: PointCloud2, topic: str) -> None:
        self._latest[topic] = msg
        self._sensor_ready[topic] = True

        # Only publish when ALL sensors have produced at least one frame
        if not all(self._sensor_ready.values()):
            return

        self._publish_merged_depth()
```

Simple but critical. The key invariant: **never push partial data to nvblox**. One frame of bad TSDF corrupts the map for as long as it takes observations to overwrite it, and ESDF queries in that region lie until then.

## Additional sync considerations

### Message filters / approximate time sync

If your sensors are truly synchronous (hardware-triggered), use ROS 2 message filters with `ApproximateTime` policy:

```python
from message_filters import ApproximateTimeSynchronizer, Subscriber

subs = [Subscriber(node, PointCloud2, topic) for topic in self._lidar_topics]
sync = ApproximateTimeSynchronizer(subs, queue_size=10, slop=0.05)
sync.registerCallback(self._on_synced)
```

This ensures callback fires only when messages within `slop` seconds arrive from ALL sensors.

### TF timing

nvblox integrates depth at the message's `header.stamp`. Your TF tree must have a valid transform from the depth frame to the fixed frame **at that time**. Common failures:

- `header.stamp` is zero → nvblox assumes "now" → may be newer than available TF → warning + drop
- Sensor clock drifts from ROS clock → TF lookup fails intermittently

Mitigations:
- Hardware-sync sensor clock to host PTP/chrony time if possible
- Increase TF buffer duration: `tf2_ros.Buffer(cache_time=rclpy.duration.Duration(seconds=5.0))`
- Validate stamps in the converter before republishing: drop frames with obviously stale stamps

### Converter output rate

Don't publish depth to nvblox faster than it can integrate. nvblox drops frames if it can't keep up, so you're not gaining anything from a 60 Hz input — you're wasting CPU on the converter.

Target: match nvblox's internal integration rate (often 10-30 Hz). Throttle the converter's publish if sensors are faster.

## Multi-sensor depth image construction

Two approaches for merging N LiDARs into one depth image:

### 1. Dedicated image per sensor, nvblox subscribes to each

```yaml
# nvblox config
input_depth_topics:
  - "/lidar_1/structured_depth/image"
  - "/lidar_2/structured_depth/image"
  - "/lidar_3/structured_depth/image"
```

Cleanest. nvblox integrates each with its own TF. Each sensor has its own `camera_info` (simulated pinhole). Works as long as your nvblox version supports multi-input.

### 2. Merged depth image in a single frame

Pick one sensor's frame as the canonical one; re-project the others into it. Publish a single merged depth. Harder (resampling, edge cases at frame boundaries) but supported by any nvblox version.

Prefer option 1 unless your nvblox version is limited.

## Testing the fix

The race condition is intermittent and depends on process startup order. To test:

1. Start nvblox
2. Start your converter
3. Start sensors in different orders across test runs
4. Compare ESDF at a known obstacle location across runs

If the ESDF is consistent regardless of startup order, you're good. Any variance indicates remaining race conditions.

Alternative: add a debug log line when the "all ready" threshold is crossed. Confirm it only fires after ALL sensors have a message, regardless of order.
