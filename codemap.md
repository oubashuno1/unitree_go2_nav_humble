# Repository Atlas: GO2-EDU

## Project Responsibility

GO2-EDU is a ROS2 Humble-based autonomous navigation system for the Unitree GO2 quadruped robot. It provides complete SLAM-based mapping, Nav2 navigation, and RMF (Robot Middleware Framework) fleet management integration. The project bridges Unitree's proprietary SDK with open-source ROS2 navigation stack, enabling autonomous navigation in real-world environments.

## System Overview

This repository implements a multi-layer architecture:

1. **Hardware Layer** - GO2 robot with L1 LiDAR, IMU, and BMS
2. **SDK Layer** - Unitree SDK2 for low-level communication
3. **ROS2 Layer** - SLAM (RTAB-Map), Navigation (Nav2), TF publishing
4. **Fleet Layer** - RMF adapter for multi-robot fleet management

## System Entry Points

### Navigation Stack
- **Primary Launch**: `unitree_go2_nav_humble/launch/navigation_humble.launch.py`
  - Starts Nav2 stack, RTAB-Map localization, TF tree, and Unitree bridge
  - Provides autonomous navigation with obstacle avoidance

### Mapping Mode
- **Mapping Launch**: `unitree_go2_nav_humble/launch/mapping_humble.launch.py`
  - RTAB-Map SLAM for building occupancy grid maps
  - Real-time visualization in RViz

### RMF Integration
- **Fleet Adapter**: `unitree_b2_manager/unitree_b2_adapter.launch.py`
  - Bridges external RMF systems with GO2 navigation
  - Handles PathRequest, ModeRequest, and FleetState messages

### Visualization
- **Robot Description**: `go2_description/launch/load_go2.launch.py`
  - Publishes URDF model and TF transforms
  - RViz visualization support

## Technology Stack

| Component | Technology | Purpose |
|-----------|-----------|---------|
| ROS2 Distribution | Humble Hawksbill | Core middleware |
| SLAM | RTAB-Map | Mapping and localization |
| Navigation | Nav2 | Path planning and control |
| DDS | CycloneDDS | ROS2 middleware implementation |
| Fleet Management | RMF | Multi-robot coordination |
| Robot SDK | Unitree SDK2 | Hardware communication |
| Build System | colcon | ROS2 package builder |

## Directory Map (Aggregated)

| Directory | Responsibility Summary | Detailed Map |
|-----------|------------------------|--------------|
| `go2_description/` | URDF robot description and visualization for GO2 quadruped. Defines joint structure, mesh models, and Gazebo simulation parameters. | [View Map](go2_description/codemap.md) |
| `unitree_go2_nav_humble/` | Core navigation package with Nav2 integration, RTAB-Map SLAM, TF publishing, and Unitree Sport API bridge. Enables autonomous mapping and navigation. | [View Map](unitree_go2_nav_humble/codemap.md) |
| `unitree_b2_manager/` | RMF fleet adapter bridging external RMF systems to GO2 navigation. Handles multi-robot coordination, battery monitoring, and task execution. | [View Map](unitree_b2_manager/codemap.md) |
| `unitree_go2_nav_interfaces/` | Custom ROS2 message definitions for GO2 navigation (NavToPose message with x, y, yaw fields). | [View Map](unitree_go2_nav_interfaces/codemap.md) |
| `unitree_ros2/example/` | Unitree SDK2 example code demonstrating low-level motor control, high-level commands, and state reading. Educational reference for SDK usage. | [View Map](unitree_ros2/example/codemap.md) |

## Core Data Flows

### Navigation Pipeline

```
GO2 Sensors (LiDAR/IMU/Odom)
    ↓
/utlidar/cloud_deskewed (PointCloud2)
/utlidar/robot_odom (Odometry)
/lowstate (Battery/Motor State)
    ↓
RTAB-Map SLAM
    ↓
/map (OccupancyGrid) + TF (map→odom)
    ↓
Nav2 Planner
    ↓
/cmd_vel_smoothed (Twist)
    ↓
high_level_ctrl (Unitree Bridge)
    ↓
/api/sport/request (SDK)
    ↓
GO2 Motors
```

### RMF Fleet Integration

```
External RMF System
    ↓
/robot_path_requests (PathRequest)
/robot_mode_requests (ModeRequest)
    ↓
unitree_b2_manager (GatewayManager)
    ↓
NavigateToPose / FollowPath Action
    ↓
Nav2 Navigation Stack
    ↓
/fleet_states (FleetState)
    ↓
External RMF System
```

## Key Topics and Services

### Sensor Topics (GO2 → ROS2)
- `/utlidar/cloud_deskewed` - PointCloud2, 10 Hz, de-skewed LiDAR
- `/utlidar/robot_odom` - Odometry, 50 Hz, wheel odometry
- `/utlidar/imu` - Imu, 200 Hz, IMU data
- `/lowstate` - LowState, 50 Hz, battery/motor state

### Control Topics (ROS2 → GO2)
- `/cmd_vel_smoothed` - Twist, Nav2 velocity commands
- `nav_twist` - NavToPose, custom navigation commands
- `/api/sport/request` - Request, Unitree SDK commands

### Navigation Topics
- `/map` - OccupancyGrid, SLAM-generated map
- `/tf` - TFMessage, coordinate transforms
- `/goal_pose` - PoseStamped, navigation targets

### RMF Topics
- `/fleet_states` - FleetState, robot fleet status
- `/robot_path_requests` - PathRequest, navigation paths
- `/robot_mode_requests` - ModeRequest, robot mode commands

## TF Frame Tree

```
map
 └─ odom (RTAB-Map)
     └─ base_link (Odometry)
         ├─ imu_link
         ├─ lidar_link
         └─ [12 leg joints...]
```

## Critical Dependencies

### ROS2 Packages
- `ros-humble-nav2-bringup` - Nav2 navigation stack
- `ros-humble-rtabmap-ros` - RTAB-Map SLAM
- `ros-humble-rmf-fleet-msgs` - RMF message types

### External Libraries
- Unitree SDK2 - Hardware communication (required at build time)
- CycloneDDS - DDS middleware (included in `unitree_ros2/`)
- yaml-cpp - Configuration parsing
- nlohmann-json3 - JSON processing

### Build Order
```bash
# Compile in this order:
colcon build --packages-select \
  unitree_api \
  unitree_go \
  unitree_hg \
  unitree_go2_nav_interfaces \
  go2_description \
  unitree_go2_nav_humble \
  unitree_b2_manager
```

## Configuration Files

| File | Purpose |
|------|---------|
| `unitree_go2_nav_humble/config/nav2_humble_params.yaml` | Nav2 planner, controller, costmap parameters |
| `unitree_go2_nav_humble/config/rtabmap_humble.yaml` | RTAB-Map SLAM parameters |
| `unitree_b2_manager/config.yaml` | RMF fleet configuration (battery, footprint, limits) |
| `go2_description/urdf/go2.urdf.xacro` | Robot URDF description |

## Quick Start Commands

```bash
# Mapping
ros2 launch unitree_go2_nav_humble mapping_humble.launch.py

# Save map
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map

# Navigation
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py

# RMF Adapter
ros2 run unitree_b2_manager unitree_b2_manager \
  -p robot_model:=go2_nav2 \
  -p fleet_name:=go2_nav2_fleet
```

## Network Configuration

- **GO2 Robot IP**: 192.168.123.161
- **Development Board**: Same subnet (e.g., 192.168.123.100/24)
- **DDS Middleware**: CycloneDDS (recommended for real-time performance)

## Troubleshooting Reference

For detailed troubleshooting, see:
- Network connectivity: `ping 192.168.123.161`
- Topic verification: `ros2 topic list | grep utlidar`
- TF tree inspection: `ros2 run tf2_tools view_frames`
- Nav2 status: `ros2 action list`

## Documentation

- **User Guide**: [GO2_EDU_GUIDE.md](GO2_EDU_GUIDE.md) - Complete operation manual
- **RMF Integration**: See `unitree_b2_manager/codemap.md` for fleet adapter details
- **Navigation Stack**: See `unitree_go2_nav_humble/codemap.md` for SLAM and Nav2 details

## Project Status

- **ROS2 Version**: Humble Hawksbill
- **Target Hardware**: Unitree GO2 Edu
- **SDK Version**: Unitree SDK2 (latest)
- **Documentation Version**: v2.0 (2026-05-09)
