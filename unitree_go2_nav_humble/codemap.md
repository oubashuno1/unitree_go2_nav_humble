# unitree_go2_nav_humble/

## Responsibility

Core navigation package for Unitree GO2 quadruped robot with ROS2 Humble. Provides complete autonomous navigation solution including:

- **SLAM-based mapping** with RTAB-Map
- **Autonomous navigation** with Nav2 stack
- **TF tree management** (map → odom → base_link)
- **Unitree SDK bridge** for motor control
- **Navigation bridge** converting Nav2 commands to GO2 format

## Design

### Node Architecture

| Node | Executable | Purpose |
|------|-----------|---------|
| `odom_tf_publisher` | odomTfPublisher | Publishes TF transforms from odometry data |
| `nav_to_pose` | navToPose | Converts Nav2 `/cmd_vel_smoothed` to custom `NavToPose` message |
| `high_level_ctrl` | high_level_ctrl | Bridges ROS2 to Unitree Sport API for motor control |
| `rtabmap` | rtabmap | RTAB-Map SLAM node for mapping and localization |
| Nav2 Stack | Various | Nav2 planner, controller, costmap, behavior server |

### TF Frame Tree

```
map
 └─ odom (RTAB-Map localization)
     └─ base_link (Odometry from GO2)
         ├─ imu_link
         ├─ lidar_link (L1 LiDAR)
         └─ [12 leg joints]
```

### Launch Files

**1. mapping_humble.launch.py**
- Starts SLAM for building occupancy grid maps
- Nodes: odomTfPublisher, RTAB-Map, RViz
- RTAB-Map parameters: `config/rtabmap_humble.yaml`
- Default topics: `/utlidar/cloud_deskewed`, `/utlidar/robot_odom`

**2. localization_humble.launch.py**
- Localization mode using pre-built map
- Nodes: odomTfPublisher, RTAB-Map
- Loads map from database: `~/.ros/go2_rtabmap.db`

**3. navigation_humble.launch.py**
- Complete autonomous navigation stack
- Includes localization, Nav2, navToPose, high_level_ctrl
- Nav2 parameters: `config/nav2_humble_params.yaml`
- Launch arguments:
  - `use_sim_time`: false
  - `use_nav2_rviz`: false
  - `start_localization`: true
  - `start_unitree_wrapper`: true

### Nav2 Configuration

**Controller Server** (`config/nav2_humble_params.yaml`)
- Controller frequency: 20 Hz
- DWB Local Planner with velocity limits:
  - `max_vel_x`: 0.5 m/s (forward)
  - `max_vel_y`: 0.2 m/s (lateral)
  - `max_vel_theta`: 1.0 rad/s (rotation)
- Goal tolerances:
  - `xy_goal_tolerance`: 0.35 m
  - `yaw_goal_tolerance`: 0.35 rad

**Costmap Configuration**
- `robot_radius`: 0.45 m
- `inflation_radius`: 0.65 m
- Obstacle layer: PointCloud2 from `/utlidar/cloud_deskewed`

### RTAB-Map SLAM Configuration

**Key Parameters** (`config/rtabmap_humble.yaml`)
- `Mem/IncrementalMemory`: true (incremental mapping)
- `Mem/InitWMWithAllNodes`: false
- Database path: `~/.ros/go2_rtabmap.db`
- Input: `/utlidar/cloud_deskewed` (PointCloud2)
- Odometry: `/utlidar/robot_odom`

## Flow

### Mapping Pipeline

```
GO2 Sensors
    ↓
/utlidar/cloud_deskewed (PointCloud2, 10 Hz)
/utlidar/robot_odom (Odometry, 50 Hz)
    ↓
odomTfPublisher
    ↓
TF: odom → base_link
    ↓
RTAB-Map SLAM
    ↓
/map (OccupancyGrid)
TF: map → odom
```

### Navigation Pipeline

```
User Goal (RViz/Topic)
    ↓
Nav2 BT Navigator
    ↓
Nav2 Planner → Global Path
    ↓
Nav2 Controller → /cmd_vel_smoothed (Twist)
    ↓
navToPose
    ↓
nav_twist (NavToPose custom message)
    ↓
high_level_ctrl
    ↓
/api/sport/request (Unitree API Request)
    ↓
GO2 Motors
```

### Data Flow Diagram

```
┌─────────────────────────────────────────────────────────────┐
│                      GO2 Robot Hardware                      │
│  L1 LiDAR → /utlidar/cloud_deskewed (10 Hz)                │
│  Odometry → /utlidar/robot_odom (50 Hz)                    │
│  IMU → /utlidar/imu (200 Hz)                               │
│  BMS → /lowstate (battery/motor state)                     │
└─────────────────────────────────────────────────────────────┘
                              ↓
┌─────────────────────────────────────────────────────────────┐
│                    RTAB-Map SLAM                             │
│  Input: PointCloud2 + Odometry                              │
│  Output: /map (OccupancyGrid) + TF (map→odom)              │
└─────────────────────────────────────────────────────────────┘
                              ↓
┌─────────────────────────────────────────────────────────────┐
│                       Nav2 Stack                             │
│  Global Planner → Local Planner → /cmd_vel_smoothed        │
│  Costmaps: obstacle_layer from PointCloud2                 │
└─────────────────────────────────────────────────────────────┘
                              ↓
┌─────────────────────────────────────────────────────────────┐
│              navToPose Bridge Node                           │
│  Converts: geometry_msgs/Twist → NavToPose                 │
│  Topic: /cmd_vel_smoothed → nav_twist                       │
└─────────────────────────────────────────────────────────────┘
                              ↓
┌─────────────────────────────────────────────────────────────┐
│             high_level_ctrl (Unitree Bridge)                 │
│  Converts: NavToPose → Unitree API Request                 │
│  Topic: nav_twist → /api/sport/request                      │
│  Sport API: Move(vx, vy, vyaw)                              │
└─────────────────────────────────────────────────────────────┘
                              ↓
┌─────────────────────────────────────────────────────────────┐
│                      GO2 Motors                              │
└─────────────────────────────────────────────────────────────┘
```

## Integration

### Input Topics (GO2 → ROS2)

| Topic | Type | Frequency | Description |
|-------|------|-----------|-------------|
| `/utlidar/cloud_deskewed` | sensor_msgs/PointCloud2 | 10 Hz | De-skewed LiDAR point cloud |
| `/utlidar/robot_odom` | nav_msgs/Odometry | 50 Hz | Robot odometry |
| `/utlidar/imu` | sensor_msgs/Imu | 200 Hz | IMU data |
| `/lowstate` | unitree_go/LowState | 50 Hz | Battery/motor state |
| `sportmodestate` | unitree_go/SportModeState | - | Sport mode state |

### Output Topics (ROS2 → GO2)

| Topic | Type | Description |
|-------|------|-------------|
| `/cmd_vel_smoothed` | geometry_msgs/Twist | Nav2 velocity commands |
| `nav_twist` | NavToPose (custom) | Navigation commands (x, y, yaw) |
| `/api/sport/request` | unitree_api/Request | Unitree Sport API commands |

### Navigation Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/map` | nav_msgs/OccupancyGrid | SLAM-generated occupancy grid |
| `/tf` | tf2_msgs/TFMessage | Coordinate transforms |
| `/goal_pose` | geometry_msgs/PoseStamped | Navigation goal from RViz |

### Nav2 Actions

| Action | Type | Description |
|--------|------|-------------|
| `/navigate_to_pose` | nav2_msgs/NavigateToPose | Navigate to single goal pose |
| `/navigate_through_poses` | nav2_msgs/NavigateThroughPoses | Navigate through waypoints |
| `/follow_path` | nav2_msgs/FollowPath | Follow predefined path |

### Dependencies

**ROS2 Packages**
- `nav2_bringup` - Nav2 navigation stack
- `rtabmap_slam`, `rtabmap_ros` - RTAB-Map SLAM
- `unitree_go`, `unitree_api` - Unitree ROS2 drivers
- `unitree_go2_nav_interfaces` - Custom NavToPose message

**External Libraries**
- Unitree SDK2 - Hardware communication
- CycloneDDS - DDS middleware

### Integration Points

**Downstream Consumers**
- `unitree_b2_manager` - RMF fleet adapter uses Nav2 actions for multi-robot coordination
- `go2_description` - URDF model for visualization and TF

**Build Order**
```bash
colcon build --packages-select \
  unitree_api unitree_go unitree_hg \
  unitree_go2_nav_interfaces \
  go2_description \
  unitree_go2_nav_humble
```

### Configuration Files

| File | Purpose |
|------|---------|
| `config/nav2_humble_params.yaml` | Nav2 planner, controller, costmap parameters |
| `config/rtabmap_humble.yaml` | RTAB-Map SLAM parameters |
| `config/mapping.rviz` | RViz visualization config for mapping |

### Quick Start

```bash
# Mapping mode
ros2 launch unitree_go2_nav_humble mapping_humble.launch.py

# Save map
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map

# Navigation mode
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py

# Without Unitree wrapper (if running separately)
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py start_unitree_wrapper:=false
```
