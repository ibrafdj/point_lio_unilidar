# Point-LIO UniLidar (ROS2 Humble)

## 1. Introduction

This is a **ROS2 Humble** port of the Point-LIO UniLidar SLAM package, implementing a **lifecycle-managed component** for robust state management.

### 1.1 Unitree LiDAR

This repository adapts the state-of-the-art lidar inertial odometry algorithm, `Point-LIO`, for use with Unitree lidar products:
- `Unitree LiDAR L1`
- `Unitree LiDAR L2`

Both `L1` and `L2` possess these features:
- Large field of view (360° × 90°)
- Non-repetitive scanning
- Low cost
- Suitable for applications in low-speed mobile robots

Official product pages:
- <https://www.unitree.com/L2>
- <https://www.unitree.com/LiDAR>

### 1.2 Point-LIO

`Point-LIO` is a robust and high-bandwidth lidar inertial odometry (LIO) with the capability to provide accurate, high-frequency odometry and reliable mapping under severe vibrations and aggressive motions.

- Paper: [Point‐LIO: Robust High‐Bandwidth Light Detection and Ranging Inertial Odometry](https://onlinelibrary.wiley.com/doi/epdf/10.1002/aisy.202200459)
- Original repository: <https://github.com/hku-mars/Point-LIO>

### 1.3 ROS2 Port Features

- **Lifecycle Node**: Full lifecycle management (unconfigured → inactive → active)
- **Auto-activation**: Launch files automatically configure and activate the node
- **Best-effort QoS**: Optimized for sensor data streaming
- **Component-based**: Can be loaded into a component container
- **Topic remapping**: Supports launch-time topic remapping

## 2. Prerequisites

### 2.1 Ubuntu and ROS2

Tested on **Ubuntu 22.04** with **ROS2 Humble**.

Install ROS2 Humble following the official guide:
- <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html>

### 2.2 Dependencies

```bash
# ROS2 packages
sudo apt install ros-humble-pcl-conversions ros-humble-pcl-ros ros-humble-tf2-eigen ros-humble-tf2-geometry-msgs

# Eigen
sudo apt install libeigen3-dev

# PCL
sudo apt install libpcl-dev
```

### 2.3 UniLidar SDK (ROS2)

For `L1` LiDAR, install the ROS2 version of unilidar_sdk.

For `L2` LiDAR, install the ROS2 version of unilidar_sdk2.

## 3. Build

### 3.1 Create Workspace and Clone

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/unitreerobotics/point_lio_unilidar.git
cd ..
```

### 3.2 Build with Colcon

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 4. Run

### 4.1 UniLidar L1

```bash
ros2 launch point_lio_unilidar mapping_unilidar_l1.launch.py
```

### 4.2 UniLidar L2

```bash
ros2 launch point_lio_unilidar mapping_unilidar_l2.launch.py
```

### 4.3 Livox Avia

```bash
ros2 launch point_lio_unilidar mapping_avia.launch.py
```

### 4.4 Livox Horizon

```bash
ros2 launch point_lio_unilidar mapping_horizon.launch.py
```

### 4.5 Velodyne VLP-16

```bash
ros2 launch point_lio_unilidar mapping_velody16.launch.py
```

### 4.6 Ouster OS1-64

```bash
ros2 launch point_lio_unilidar mapping_ouster64.launch.py
```

## 5. Launch Arguments

All launch files support the following arguments:

| Argument | Default | Description |
|----------|---------|-------------|
| `use_sim_time` | `false` | Use simulation clock |
| `config_file` | LiDAR-specific | Path to configuration YAML |
| `rviz_config` | LiDAR-specific | Path to RViz2 configuration |
| `use_rviz` | `true` | Launch RViz2 visualization |

Example with custom arguments:

```bash
ros2 launch point_lio_unilidar mapping_unilidar_l1.launch.py use_sim_time:=true use_rviz:=false
```

## 6. Topic Remapping

Default topics:
- LiDAR: `/livox/lidar`
- IMU: `/livox/imu`

To remap topics at launch time:

```bash
ros2 launch point_lio_unilidar mapping_unilidar_l1.launch.py \
  --ros-args -r /livox/lidar:=/my_lidar/points -r /livox/imu:=/my_imu/data
```

## 7. Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/cloud_registered` | `sensor_msgs/msg/PointCloud2` | Registered point cloud |
| `/cloud_registered_body` | `sensor_msgs/msg/PointCloud2` | Point cloud in body frame |
| `/cloud_effected` | `sensor_msgs/msg/PointCloud2` | Effective points used |
| `/Laser_map` | `sensor_msgs/msg/PointCloud2` | Global map (dense) |
| `/aft_mapped_to_init` | `nav_msgs/msg/Odometry` | Odometry output |
| `/path` | `nav_msgs/msg/Path` | Trajectory path |
| `/planner_normal` | `visualization_msgs/msg/Marker` | Normal vectors for visualization |

## 8. TF Frames

The node publishes the following transforms:
- `odom` → `body` (or custom frame names from config)

## 9. Configuration

Configuration files are located in the `config/` directory. Key parameters:

```yaml
# LiDAR type: 1=AVIA, 2=VELO16, 3=OUST64, 4=HESAIxt32, 5=UNILIDAR
lidar_type: 5

# IMU parameters
imu_en: true
gravity_align: true

# Extrinsics (LiDAR to IMU)
extrinsic_T: [0.0, 0.0, 0.0]
extrinsic_R: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]

# Map parameters
filter_size_surf: 0.5
filter_size_map: 0.5
cube_side_length: 1000.0
```

## 10. Lifecycle Management

The node implements ROS2 lifecycle states:

1. **Unconfigured**: Initial state after node creation
2. **Inactive**: Configured but not processing data
3. **Active**: Fully operational, processing sensor data
4. **Finalized**: Clean shutdown

The launch files automatically transition through configure → activate states.

To manually control lifecycle:

```bash
# Check current state
ros2 lifecycle get /pointlio_mapping

# Trigger transitions
ros2 lifecycle set /pointlio_mapping configure
ros2 lifecycle set /pointlio_mapping activate
ros2 lifecycle set /pointlio_mapping deactivate
ros2 lifecycle set /pointlio_mapping cleanup
```

## 11. Troubleshooting

### Build errors with PCL

Ensure PCL 1.10+ is installed:
```bash
sudo apt install libpcl-dev
```

### Missing tf2_eigen

```bash
sudo apt install ros-humble-tf2-eigen
```

### Node not receiving data

1. Check topic names match your sensor driver
2. Verify QoS compatibility (best_effort vs reliable)
3. Use `ros2 topic echo` to verify data is being published

## 12. License

BSD License - See [LICENSE](LICENSE) file for details.

## 13. Acknowledgments

- Original Point-LIO: [HKU-MARS Lab](https://github.com/hku-mars/Point-LIO)
- IKFoM toolkit: [HKU-MARS Lab](https://github.com/hku-mars/IKFoM)
- ikd-Tree: [HKU-MARS Lab](https://github.com/hku-mars/ikd-Tree)
