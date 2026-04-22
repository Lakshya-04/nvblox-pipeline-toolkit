# 02 — Setup

Install isaac_ros_nvblox and its dependencies.

## System requirements

| Requirement | Tested |
|---|---|
| OS | Ubuntu 22.04 for ROS 2 Humble |
| GPU | CUDA-capable (compute ≥ 5.2). RTX 3050 minimum, Jetson Orin preferred |
| CUDA | 11.8+ (matches isaac_ros_nvblox build) |
| ROS 2 | Humble |
| Memory | 4+ GB GPU, 8+ GB RAM |

## Install isaac_ros_nvblox

```bash
cd ~/ros2_ws/src
git clone -b release-3.2 https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select \
    nvblox_ros nvblox_ros_common nvblox_msgs nvblox_rviz_plugin
source install/setup.bash
```

Verify:
```bash
ros2 pkg executables nvblox_ros
# expect: nvblox_node
```

## Pick a depth source

nvblox needs one of:

### Option A: RGBD camera (simplest)

Example with Intel RealSense:
```bash
sudo apt install ros-humble-realsense2-camera ros-humble-realsense2-description
```

Launch the camera then nvblox — the camera publishes `depth/image_rect_raw` and `depth/camera_info` which nvblox subscribes to (after remaps).

### Option B: LiDAR

Use the `wall_extrapolation_node` in this repo (or its sibling LiDAR→structured depth converter once ported) to produce depth images that nvblox can consume.

### Option C: Multi-sensor

Combine A + B. Wire multiple depth topics as separate nvblox inputs. See [05_multi_sensor_sync.md](05_multi_sensor_sync.md) for race-condition fixes.

## Install this toolkit

```bash
git clone https://github.com/Lakshya-04/nvblox-pipeline-toolkit.git ~/nvblox-pipeline-toolkit
cd ~/nvblox-pipeline-toolkit
pip install -r requirements.txt  # numpy, pyyaml, sensor_msgs_py (via apt)
```

Or use it as a submodule of another repo (as in `cumotion-deployment-toolkit`).

## Test with the included launch

```bash
# Terminal 1: robot state publisher for your URDF (or an existing MoveIt launch)
# Terminal 2: nvblox
ros2 launch $PWD/launch/perception_esdf.launch.py

# Terminal 3: inspect topics
ros2 topic list | grep nvblox
ros2 topic hz /nvblox_node/esdf_pointcloud   # should be ~10 Hz when depth is live
```

If no depth source is publishing, nvblox stays silent on output topics — this is normal.

## Troubleshooting install

**CUDA mismatch:** isaac_ros_nvblox is built against specific CUDA versions. If you get runtime `CUDA driver version is insufficient`, check your driver with `nvidia-smi` and match the CUDA toolkit you have installed.

**Missing dependencies at runtime:** `rosdep` doesn't always catch GPU-side deps. If nvblox fails at launch with missing-library errors, apt-install `libglvnd0`, `libgl1`, `libegl1`.

**Jetson-specific:** on Orin, the build requires `ros-humble-isaac-ros-common` which provides the cross-compile headers. Install from the ISAAC-ROS apt source.

See [08_debugging.md](08_debugging.md) for runtime issues.
