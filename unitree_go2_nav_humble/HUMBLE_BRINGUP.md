# Unitree Go2 ROS 2 Humble Nav2/RTAB-Map bringup

这个包是从原 `unitree_go2_nav` 独立出来的 Humble 版本；在本仓库中，它已经替代旧导航包作为主要 GO2 Nav2 bringup：

```text
unitree_go2_nav_humble/
  unitree_go2_nav_humble/     # Humble 专用导航包
  unitree_go2_nav_interfaces/ # nav_twist 自定义消息
  go2_description/            # GO2 模型
  unitree_ros2/               # Unitree ROS2 消息定义
  unitree_b2_manager/         # RMF 对接适配层
```

## 依赖

```bash
sudo apt install \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-rtabmap-ros \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-joint-state-publisher \
  ros-humble-robot-state-publisher \
  ros-humble-xacro
```

Go2 建议使用 CycloneDDS：

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

## 预期 Go2 话题

- `/utlidar/robot_odom`：`nav_msgs/msg/Odometry`
- `/utlidar/cloud_deskewed`：`sensor_msgs/msg/PointCloud2`

如实际话题不同，可通过 launch 参数覆盖。

## 建图

```bash
ros2 launch unitree_go2_nav_humble mapping_humble.launch.py \
  database_path:=$HOME/maps/go2_rtabmap.db \
  use_rviz:=true
```

## 导出 pgm + yaml

```bash
ros2 run nav2_map_server map_saver_cli \
  -f $HOME/maps/site_map \
  --ros-args -p map_subscribe_transient_local:=true
```

## 定位 + 导航

```bash
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py \
  database_path:=$HOME/maps/go2_rtabmap.db \
  use_nav2_rviz:=true
```

## 构建

```bash
colcon build --packages-select \
  unitree_go2_nav_interfaces \
  go2_description \
  unitree_api \
  unitree_go \
  unitree_hg \
  unitree_go2_nav_humble
```

注意：本包复用本仓库根目录里的 `go2_description` 和 `unitree_go2_nav_interfaces`。
同时，SDK wrapper 依赖 Unitree ROS2 消息包：

```text
unitree_api
unitree_go
```

它们当前来自本仓库中的：

```text
unitree_ros2/cyclonedds_ws/unitree/
```

## Unitree SDK wrapper

本包已经内置原版 `unitree_ros2/example` 里的高层运动 wrapper，节点名：

```text
high_level_ctrl
```

完整控制链路为：

```text
Nav2
  ↓ /cmd_vel_smoothed
navToPose
  ↓ nav_twist
high_level_ctrl
  ↓ /api/sport/request
Unitree ROS2 bridge / SDK
  ↓
Go2
```

`navigation_humble.launch.py` 默认会启动 `high_level_ctrl`。如需只启动 Nav2、不向机器狗发运动请求：

```bash
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py \
  start_unitree_wrapper:=false
```

`high_level_ctrl` 默认参数：

```text
sport_state_topic: sportmodestate
sport_request_topic: /api/sport/request
nav_twist_topic: nav_twist
max_vx: 0.5
max_vy: 0.2
max_vyaw: 1.0
command_timeout_s: 0.5
```

如果现场 Unitree bridge 的话题名不同，需要在 launch 中调整这些参数。
