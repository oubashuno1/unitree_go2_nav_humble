# ROS2 Navigation for Unitree GO2

Navigation and SLAM package for Unitree GO2 using RTAB-Map and Nav2.

## Requirements

- Unitree GO2 in high level mode with [Unitree SDK wrapper](https://github.com/Sayantani-Bhattacharya/unitree_ros2)
- **ROS2 Humble**
- RTAB-Map
- Nav2 stack
- `ros-humble-pointcloud-to-laserscan`

## Install Dependencies

```bash
sudo apt install ros-humble-nav2-bringup ros-humble-rtabmap-ros ros-humble-pointcloud-to-laserscan
```

## Setup

1. Clone the repository:
   ```bash
   mkdir -p ~/go2_nav_ws/src && cd ~/go2_nav_ws/src
   git clone <this-repo-url>
   cd unitree_go2_nav
   ```

2. Pull the Unitree SDK Wrapper submodule:
   ```bash
   cd unitree_ros2
   git clone <unitree_ros2-repo-url>
   ```

3. Follow the setup and build instructions in the unitree_ros2 package ReadMe to connect to the real robot.

4. Build the workspace:
   ```bash
   cd ~/go2_nav_ws
   source /opt/ros/humble/setup.bash
   colcon build
   source install/setup.bash
   ```

## Usage

### 1. Mapping Only

```bash
ros2 launch unitree_go2_nav mapping.launch.py
```

The robot needs to move a bit initially for the map to be generated.

### 2. Navigation (Mapping + Nav2)

Terminal 1 — Launch navigation stack:
```bash
ros2 launch unitree_go2_nav navigation.launch.py
```

Terminal 2 — Launch high-level controller:
```bash
cd unitree_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
./install/unitree_ros2_example/bin/high_level_ctrl
```

In RViz, use the **2D Goal Pose** button to send navigation goals to GO2.

## Architecture

```
GO2 LiDAR (/utlidar/cloud_deskewed)
    │
    ├─► RTAB-Map (SLAM) ──► map→odom TF + occupancy grid
    │
    └─► pointcloud_to_laserscan ──► /scan (2D LaserScan for Nav2 costmaps)

GO2 Odometry (/utlidar/robot_odom)
    │
    └─► odomTfPublisher ──► odom→base_link TF + /odom topic

Nav2 Pipeline:
  /cmd_vel_smoothed ──► navToPose ──► nav_twist ──► high_level_ctrl ──► /api/sport/request
```

## Key Parameters

| Parameter | Value | Location |
|-----------|-------|----------|
| robot_radius | 0.25 m | `config/nav2_params.yaml` |
| inflation_radius | 0.55 m | `config/nav2_params.yaml` |
| max_velocity | 0.5 m/s | `config/nav2_params.yaml` |
| Controller | DWB | `config/nav2_params.yaml` |
| Planner | Navfn (Dijkstra) | `config/nav2_params.yaml` |

## Known Issues

- URDF joint states do not fully match the real robot's joint states
- `base_footprint` height is fixed at 0.213m (standing height) — varies during walking

## Developing Autonomy Packages

Add this as a submodule:

```bash
git submodule add <this-repo-url>
git submodule update --init --recursive
git commit -m "Added submodule unitree_go2_nav"
```
