# GO2-EDU 操作指南

## 宇树 GO2 机器狗 + ROS2 Humble Nav2 + RMF 对接

本文档描述如何使用本项目实现 GO2 机器狗的自主建图、导航，以及通过 `unitree_b2_manager` 适配层与外部 RMF 系统对接。

> **说明**：本仓库不包含完整 RMF 系统。`unitree_b2_manager` 是 RMF 对接适配层（Fleet Gateway），负责接收外部 RMF 发布的路径/模式请求，并上报车队状态。完整的 RMF 调度系统需另行部署。

---

## 目录

1. [系统概述](#1-系统概述)
2. [硬件准备](#2-硬件准备)
3. [软件安装](#3-软件安装)
4. [项目结构](#4-项目结构)
5. [编译项目](#5-编译项目)
6. [连接 GO2 机器狗](#6-连接-go2-机器狗)
7. [建图操作](#7-建图操作)
8. [导航操作](#8-导航操作)
9. [RMF 对接](#9-rmf-对接)
10. [配置说明](#10-配置说明)
11. [故障排查](#11-故障排查)
12. [话题和服务列表](#12-话题和服务列表)

---

## 1. 系统概述

### 1.1 架构图

```
┌─────────────────────────────────────────────────────────────────────────┐
│                           开发板 (Ubuntu 22.04)                          │
│                                                                         │
│  ┌──────────────────────┐    ┌─────────────────────┐                   │
│  │ unitree_go2_nav_humble│    │ unitree_b2_manager   │                   │
│  │ (Nav2 + RTAB-Map)     │    │ (RMF 对接适配层)     │                   │
│  │                       │    │                      │                   │
│  │ - RTAB-Map SLAM       │    │ - 接收外部 RMF 请求   │                   │
│  │ - Nav2 导航           │    │ - 发布 /fleet_states  │                   │
│  │ - TF 发布             │◄───│ - 电量上报            │                   │
│  │ - high_level_ctrl     │    │ - 导航模式切换        │                   │
│  │   (集成在 launch 中)  │    │                      │                   │
│  └────────┬──────────────┘    └────────┬─────────────┘                   │
│           │                            │                                 │
│           │ /cmd_vel_smoothed          │ RMF Topics                      │
│           ▼                            ▼                                 │
│  ┌─────────────────────────────────────────────────────────────────────┐ │
│  │              high_level_ctrl (Unitree SDK, 集成在 launch 中)         │ │
│  │              /api/sport/request → GO2 电机                          │ │
│  └─────────────────────────────────────────────────────────────────────┘ │
└─────────────────────────────────────────────────────────────────────────┘
                                    │
                                    │ WiFi / 有线网络
                                    ▼
                         ┌─────────────────────┐
                         │   GO2 机器狗         │
                         │   - L1 LiDAR        │
                         │   - IMU             │
                         │   - 电池 (BMS)      │
                         └─────────────────────┘
```

### 1.2 数据流

```
GO2 LiDAR (/utlidar/cloud_deskewed)
    │
    ├─► RTAB-Map SLAM ──► map→odom TF + /map (OccupancyGrid)
    │
    └─► Nav2 costmap obstacle_layer (PointCloud2 障碍物输入)

GO2 Odometry (/utlidar/robot_odom)
    │
    └─► odomTfPublisher ──► odom→base_link TF

Nav2 导航:
  外部 RMF PathRequest ──► unitree_b2_manager (Go2Nav2Robot)
                                  │
                                  ├─ navigate_to_pose 模式 ──► Nav2 NavigateToPose Action
                                  └─ follow_path 模式    ──► Nav2 FollowPath Action
                                                                  │
                                                                  ▼
                                                  Nav2 Planner → /cmd_vel_smoothed
                                                                  │
                                                                  ▼
                                                  navToPose → nav_twist → high_level_ctrl
                                                                  │
                                                                  ▼
                                                        Unitree Sport API → 电机

电量:
  /lowstate (msg.bms_state.soc) ──► unitree_b2_manager ──► /fleet_states (battery_percent)
```

---

## 2. 硬件准备

### 2.1 设备清单

| 设备 | 说明 |
|------|------|
| GO2 机器狗 (Edu版) | 宇树科技四足机器人 |
| 开发板 | Ubuntu 22.04 + ROS2 Humble |
| 网线/ WiFi | 连接 GO2 和开发板 |
| 路由器 (可选) | 用于固定 IP |

### 2.2 网络配置

GO2 机器狗默认 IP：`192.168.123.161`

开发板需要与 GO2 在同一网段：

```bash
# 方法一：通过路由器
# 确保开发板和 GO2 连接同一路由器

# 方法二：直连 (需配置静态 IP)
sudo ip addr add 192.168.123.100/24 dev eth0
```

验证连接：

```bash
ping 192.168.123.161
```

---

## 3. 软件安装

### 3.1 系统要求

- Ubuntu 22.04 LTS
- ROS2 Humble

### 3.2 安装 ROS2 Humble

```bash
# 添加 ROS2 源
sudo apt update && sudo apt install -y curl gnupg lsb-release
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 安装 ROS2
sudo apt update
sudo apt install -y ros-humble-desktop

# 环境变量
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 3.3 安装依赖包

```bash
# Nav2 和 RTAB-Map
sudo apt install -y \
    ros-humble-nav2-bringup \
    ros-humble-rtabmap-ros \
    ros-humble-rmw-cyclonedds-cpp

# RMF 消息包 (用于 unitree_b2_manager)
sudo apt install -y \
    ros-humble-rmf-fleet-msgs \
    ros-humble-rmf-task-msgs \
    ros-humble-rmf-dispenser-msgs \
    ros-humble-rmf-ingestor-msgs \
    ros-humble-rmf-workcell-msgs

# 其他工具
sudo apt install -y \
    python3-colcon-common-extensions \
    python3-rosdep \
    yaml-cpp-dev \
    nlohmann-json3-dev
```

### 3.4 Unitree SDK2

`unitree_b2_manager` 编译需要 Unitree SDK2。CMake 会按以下顺序查找：

1. 环境变量 `UNITREE_SDK_PATH`
2. `unitree_sdk2-main`（仓库同级目录）
3. `/home/boco/go2-edu/unitree_sdk2`

```bash
# 如果尚未安装，可手动克隆
cd ~/go2-edu
git clone https://github.com/unitreerobotics/unitree_sdk2.git unitree_sdk2
```

---

## 4. 项目结构

```
unitree_go2_nav_humble/              # 本仓库根目录
├── unitree_go2_nav_humble/          # ROS2 Nav2 导航包 (底层导航)
│   ├── launch/
│   │   ├── mapping_humble.launch.py       # 建图 launch
│   │   ├── localization_humble.launch.py  # 定位 launch
│   │   └── navigation_humble.launch.py    # 导航 launch (含 high_level_ctrl)
│   ├── config/
│   │   ├── nav2_humble_params.yaml  # Nav2 参数
│   │   ├── rtabmap_humble.yaml      # RTAB-Map 参数
│   │   └── mapping.rviz             # RViz 配置
│   └── src/
│       ├── odomTf.cpp               # TF 发布节点
│       ├── navToPose.cpp            # Nav2→Unitree 桥接
│       ├── high_level_ctrl.cpp      # 高层控制 (集成在 launch 中)
│       └── ros2_sport_client.cpp    # Unitree Sport API 客户端
│
├── unitree_b2_manager/              # RMF 对接适配层 (Fleet Gateway)
│   ├── include/unitree_b2_manager/
│   │   ├── go2_nav2_robot.hpp       # Nav2 GO2 接口
│   │   └── ...
│   ├── src/
│   │   ├── go2_nav2_robot.cpp       # Nav2 GO2 实现
│   │   ├── gateway_manager.cpp      # RMF 网关
│   │   └── main.cpp
│   ├── scripts/
│   │   └── unitree_robot_manager.py # 进程管理
│   ├── config.yaml                  # RMF Fleet 配置
│   └── unitree_b2_adapter.launch.py # 适配层 launch
│
├── unitree_go2_nav_interfaces/      # 自定义消息接口
│   └── msg/
│
├── go2_description/                 # GO2 URDF 模型
│
├── unitree_ros2/                    # Unitree ROS2 SDK 示例
│
└── GO2_EDU_GUIDE.md                 # 本文档
```

---

## 5. 编译项目

### 5.1 一次性编译所有包

```bash
cd ~/go2/unitree_go2_nav_humble

source /opt/ros/humble/setup.bash

colcon build --symlink-install \
  --packages-select \
    unitree_api \
    unitree_go \
    unitree_hg \
    unitree_go2_nav_interfaces \
    go2_description \
    unitree_go2_nav_humble \
    unitree_b2_manager

source install/setup.bash
```

> **注意**：`unitree_api`、`unitree_go`、`unitree_hg` 是 Unitree ROS2 驱动包，位于 `unitree_ros2/` 下，需先编译。

### 5.2 环境变量

```bash
echo "source ~/go2/unitree_go2_nav_humble/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## 6. 连接 GO2 机器狗

### 6.1 确认网络连通

```bash
ping 192.168.123.161
```

### 6.2 验证 Unitree 话题

```bash
# 检查 Unitree 话题是否发布
ros2 topic list | grep utlidar

# 应该看到：
# /utlidar/cloud          - 原始点云
# /utlidar/cloud_deskewed - 去畸变点云
# /utlidar/robot_odom     - 里程计
```

检查话题频率：

```bash
ros2 topic hz /utlidar/cloud_deskewed
ros2 topic hz /utlidar/robot_odom
```

> **说明**：`high_level_ctrl` 已集成在 `navigation_humble.launch.py` 中（默认 `start_unitree_wrapper:=true`），无需单独启动。

---

## 7. 建图操作

### 7.1 启动建图

```bash
source ~/go2/unitree_go2_nav_humble/install/setup.bash

ros2 launch unitree_go2_nav_humble mapping_humble.launch.py
```

启动后会打开 RViz，显示：
- 点云数据
- 当前位姿
- 正在构建的地图

### 7.2 控制机器狗移动建图

**方法一：手柄控制**

使用 GO2 配套手柄控制机器狗行走。

**方法二：键盘控制（需要同时启动控制桥）**

`mapping_humble.launch.py` 只负责建图/TF/RTAB-Map，不会默认启动 `navToPose` 和 `high_level_ctrl`。如果建图时不用手柄，而想通过 ROS 速度话题移动机器狗，可以另开终端启动完整导航 launch，或单独启动 `navToPose` + `high_level_ctrl`。

推荐建图阶段优先使用 GO2 手柄移动。若确认控制桥已启动，可发布速度：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel_smoothed
```

**方法三：发布速度命令（同样要求控制桥已启动）**

```bash
ros2 topic pub /cmd_vel_smoothed geometry_msgs/msg/Twist \
  "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

### 7.3 建图技巧

1. **慢速移动**：保持 0.2-0.3 m/s 的速度
2. **覆盖完整**：确保所有区域都被扫描
3. **闭环检测**：回到起点让 RTAB-Map 进行闭环校正
4. **观察 RViz**：确认地图质量

### 7.4 保存地图

建图完成后，保存为 `.pgm` + `.yaml` 格式：

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
```

生成的文件：
```
~/maps/
├── my_map.pgm    # 栅格地图图像
└── my_map.yaml   # 元数据文件
```

### 7.5 地图文件说明

**my_map.yaml 内容示例：**

```yaml
image: my_map.pgm
resolution: 0.050000
origin: [-10.0, -10.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

| 参数 | 说明 |
|------|------|
| image | 地图图像文件名 |
| resolution | 分辨率 (米/像素) |
| origin | 地图原点坐标 (x, y, yaw) |
| occupied_thresh | 占用阈值 |
| free_thresh | 空闲阈值 |

---

## 8. 导航操作

### 8.1 启动导航栈

```bash
source ~/go2/unitree_go2_nav_humble/install/setup.bash

ros2 launch unitree_go2_nav_humble navigation_humble.launch.py
```

这会启动：
- RTAB-Map SLAM (定位)
- Nav2 导航栈
- `navToPose` 桥接节点
- `high_level_ctrl` 高层控制（默认 `start_unitree_wrapper:=true`）

可选参数：

```bash
# 不启动 high_level_ctrl（例如已在别处运行）
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py start_unitree_wrapper:=false

# 启动 RViz
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py use_nav2_rviz:=true
```

### 8.2 在 RViz 中发送导航目标

1. 在 RViz 工具栏点击 **"2D Goal Pose"** 按钮
2. 在地图上点击并拖动设置目标位置和方向
3. 机器狗会自动规划路径并导航

### 8.3 通过命令行发送目标

```bash
ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}" --once
```

### 8.4 验证导航状态

```bash
# 查看 TF 树
ros2 run tf2_tools view_frames

# 查看 Nav2 状态
ros2 action list
ros2 action info /navigate_to_pose
```

---

## 9. RMF 对接

### 9.1 概述

`unitree_b2_manager` 是 RMF 对接适配层（Fleet Gateway），**不是**完整 RMF 系统。它的职责：

- 订阅外部 RMF 发布的 `/robot_path_requests` 和 `/robot_mode_requests`
- 将路径请求转换为 Nav2 Action 调用
- 从 `/lowstate` 读取电量（`msg.bms_state.soc`），上报到 `/fleet_states`
- 发布 `/fleet_states` 供外部 RMF 订阅

外部 RMF 系统需要：
- 发布 `/robot_path_requests`（rmf_fleet_msgs/PathRequest）
- 发布 `/robot_mode_requests`（rmf_fleet_msgs/ModeRequest）
- 订阅 `/fleet_states`（rmf_fleet_msgs/FleetState）

### 9.2 启动适配层

```bash
source ~/go2/unitree_go2_nav_humble/install/setup.bash

ros2 run unitree_b2_manager unitree_b2_manager \
  --ros-args \
  -p robot_name:=go2_robot \
  -p fleet_name:=go2_nav2_fleet \
  -p robot_model:=go2_nav2 \
  -p level_name:=L1
```

#### 导航模式选择

Go2Nav2Robot 支持两种导航模式，通过参数 `go2_nav2_navigation_mode` 切换：

```bash
# 使用 NavigateToPose（默认，逐点导航）
ros2 run unitree_b2_manager unitree_b2_manager \
  --ros-args \
  -p robot_model:=go2_nav2 \
  -p go2_nav2_navigation_mode:=navigate_to_pose

# 使用 FollowPath（整条路径跟随）
ros2 run unitree_b2_manager unitree_b2_manager \
  --ros-args \
  -p robot_model:=go2_nav2 \
  -p go2_nav2_navigation_mode:=follow_path
```

### 9.3 RMF 任务接口

#### 9.3.1 发送路径请求 (PathRequest)

```bash
ros2 topic pub /robot_path_requests rmf_fleet_msgs/msg/PathRequest \
  "{
    fleet_name: 'go2_nav2_fleet',
    robot_name: 'go2_robot',
    task_id: 'task_001',
    path: [
      {x: 0.0, y: 0.0, yaw: 0.0, level_name: 'L1'},
      {x: 2.0, y: 0.0, yaw: 0.0, level_name: 'L1'},
      {x: 2.0, y: 2.0, yaw: 1.57, level_name: 'L1'}
    ]
  }"
```

#### 9.3.2 发送模式请求 (ModeRequest)

```bash
# 暂停
ros2 topic pub /robot_mode_requests rmf_fleet_msgs/msg/ModeRequest \
  "{fleet_name: 'go2_nav2_fleet', robot_name: 'go2_robot', mode: {mode: 2}}"

# 恢复 (IDLE)
ros2 topic pub /robot_mode_requests rmf_fleet_msgs/msg/ModeRequest \
  "{fleet_name: 'go2_nav2_fleet', robot_name: 'go2_robot', mode: {mode: 0}}"
```

#### 9.3.3 查看 FleetState

```bash
ros2 topic echo /fleet_states
```

### 9.4 完整启动顺序

```
1. 导航栈 (Terminal 1)
   └─ ros2 launch unitree_go2_nav_humble navigation_humble.launch.py
      (含 high_level_ctrl + navToPose + Nav2 + RTAB-Map 定位)

2. RMF 适配层 (Terminal 2)
   └─ ros2 run unitree_b2_manager unitree_b2_manager \
        -p robot_model:=go2_nav2 \
        -p fleet_name:=go2_nav2_fleet

3. 外部 RMF 系统 (Terminal 3, 需自行部署)
   └─ 发布 /robot_path_requests, 订阅 /fleet_states
```

---

## 10. 配置说明

### 10.1 Nav2 参数配置

文件：`unitree_go2_nav_humble/config/nav2_humble_params.yaml`

关键参数：

```yaml
controller_server:
  ros__parameters:
    controller_frequency: 20.0
    FollowPath:
      plugin: "dwb_core::DWBLocalPlanner"
      max_vel_x: 0.5      # 最大前进速度 (m/s)
      min_vel_x: -0.15    # 最大后退速度
      max_vel_y: 0.2      # 最大横移速度
      max_vel_theta: 1.0  # 最大角速度 (rad/s)

local_costmap:
  local_costmap:
    ros__parameters:
      robot_radius: 0.45      # 机器人半径 (m)
      inflation_radius: 0.65  # 膨胀半径 (m)
      obstacle_layer:
        cloud:
          topic: /utlidar/cloud_deskewed
          data_type: PointCloud2

global_costmap:
  global_costmap:
    ros__parameters:
      robot_radius: 0.45
```

### 10.2 RMF Fleet 配置

文件：`unitree_b2_manager/config.yaml`

```yaml
rmf_fleet_go2_nav2:
  name: "go2_nav2_fleet"
  limits:
    linear: [0.5, 0.5]   # [velocity, acceleration]
    angular: [1.0, 1.0]
  profile:
    footprint: 0.3       # 机器人半径
    vicinity: 0.5
  battery_system:
    voltage: 28.8
    capacity: 15.0
  recharge_threshold: 0.20
```

### 10.3 坐标转换参数

如果 RMF 地图与 RTAB-Map 坐标系不对齐，需要设置转换参数：

```bash
ros2 run unitree_b2_manager unitree_b2_manager \
  --ros-args \
  -p robot_model:=go2_nav2 \
  -p map_translation_x:=0.5 \
  -p map_translation_y:=0.3 \
  -p map_rotation:=0.1 \
  -p map_scale:=1.0
```

---

## 11. 故障排查

### 11.1 常见问题

#### 问题 1：无法连接 GO2

```bash
# 检查网络
ping 192.168.123.161

# 检查 Unitree DDS
ros2 topic list | grep utlidar
```

**解决方案：**
- 确认网线连接
- 检查 IP 配置
- 重启 GO2

#### 问题 2：TF 树断裂

```bash
ros2 run tf2_tools view_frames
# 查看 frames.pdf
```

**解决方案：**
- 确认 odomTfPublisher 节点运行
- 检查 /utlidar/robot_odom 话题

#### 问题 3：Nav2 不执行路径

```bash
# 检查 Nav2 状态
ros2 action list
ros2 action info /navigate_to_pose

# 检查 costmap
ros2 topic hz /local_costmap/costmap
```

**解决方案：**
- 当前 Humble 导航包默认直接使用 `/utlidar/cloud_deskewed` 作为 PointCloud2 障碍物输入，不依赖 `/scan`
- 检查 `/utlidar/cloud_deskewed` 是否有数据，以及 local/global costmap 是否正常更新

#### 问题 4：地图质量差

**解决方案：**
- 降低移动速度
- 增加 RTAB-Map 分辨率
- 调整 LiDAR 高度过滤参数

#### 问题 5：电量显示异常

```bash
# 检查 /lowstate 是否有 BMS 数据
ros2 topic echo /lowstate --once | grep bms_state
```

**解决方案：**
- 确认 GO2 固件支持 BMS 状态上报
- 检查 `/lowstate` 话题是否正常发布

### 11.2 日志级别调整

```bash
ros2 run unitree_go2_nav_humble odomTfPublisher --ros-args --log-level debug
```

### 11.3 重置系统

```bash
# 杀死所有 ROS2 节点
killall -9 ros2

# 清理共享内存
rm -rf /dev/shm/ros2_*

# 重启
```

---

## 12. 话题和服务列表

### 12.1 输入话题 (GO2 → ROS2)

| 话题 | 类型 | 频率 | 说明 |
|------|------|------|------|
| `/utlidar/cloud_deskewed` | sensor_msgs/PointCloud2 | ~10 Hz | 去畸变点云 |
| `/utlidar/robot_odom` | nav_msgs/Odometry | ~50 Hz | 里程计 |
| `/utlidar/imu` | sensor_msgs/Imu | ~200 Hz | IMU 数据 |
| `/lowstate` | unitree_go/msg/LowState | ~50 Hz | 底层状态（含 BMS 电量） |

### 12.2 输出话题 (ROS2 → GO2)

| 话题 | 类型 | 说明 |
|------|------|------|
| `/cmd_vel_smoothed` | geometry_msgs/Twist | Nav2 速度命令 |
| `nav_twist` | unitree_go2_nav_interfaces/NavToPose | 自定义速度命令 |
| `/api/sport/request` | unitree_api/Request | Unitree SDK 请求 |

### 12.3 导航相关话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/map` | nav_msgs/OccupancyGrid | RTAB-Map 发布的地图 |
| `/utlidar/cloud_deskewed` | sensor_msgs/PointCloud2 | Nav2 costmap 障碍物输入 |
| `/tf` | tf2_msgs/TFMessage | 坐标变换 |

### 12.4 RMF 话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/fleet_states` | rmf_fleet_msgs/FleetState | 车队状态（由 unitree_b2_manager 发布） |
| `/robot_path_requests` | rmf_fleet_msgs/PathRequest | 路径请求（由外部 RMF 发布） |
| `/robot_mode_requests` | rmf_fleet_msgs/ModeRequest | 模式请求（由外部 RMF 发布） |

### 12.5 Nav2 Action

| Action | 说明 |
|--------|------|
| `/navigate_to_pose` | 导航到指定位姿 |
| `/navigate_through_poses` | 经过多个航点 |
| `/follow_path` | 跟随路径 |

---

## 附录 A：快速命令参考

```bash
# === 建图 ===
ros2 launch unitree_go2_nav_humble mapping_humble.launch.py

# === 保存地图 ===
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map

# === 导航 (含 high_level_ctrl) ===
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py

# === RMF 适配层 ===
ros2 run unitree_b2_manager unitree_b2_manager \
  -p robot_model:=go2_nav2 \
  -p fleet_name:=go2_nav2_fleet

# === 查看话题 ===
ros2 topic list
ros2 topic hz /utlidar/cloud_deskewed
ros2 topic echo /fleet_states

# === 查看电量 ===
ros2 topic echo /lowstate --once | grep bms_state

# === TF 调试 ===
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo map base_link
```

---

## 附录 B：文件清单

| 目录 | 文件 | 用途 |
|------|------|------|
| `unitree_go2_nav_humble/launch/` | mapping_humble.launch.py | 建图启动文件 |
| | localization_humble.launch.py | 定位启动文件 |
| | navigation_humble.launch.py | 导航启动文件（含 high_level_ctrl） |
| `unitree_go2_nav_humble/config/` | nav2_humble_params.yaml | Nav2 参数 |
| | rtabmap_humble.yaml | RTAB-Map 参数 |
| | mapping.rviz | RViz 配置 |
| `unitree_go2_nav_humble/src/` | odomTf.cpp | TF 发布节点 |
| | navToPose.cpp | 速度桥接节点 |
| | high_level_ctrl.cpp | 高层控制节点 |
| | ros2_sport_client.cpp | Unitree Sport API 客户端 |
| `unitree_b2_manager/src/` | go2_nav2_robot.cpp | Nav2 GO2 接口 |
| | gateway_manager.cpp | RMF 网关 |
| `unitree_b2_manager/scripts/` | unitree_robot_manager.py | 进程管理 |
| `unitree_b2_manager/` | config.yaml | RMF Fleet 配置 |
| | unitree_b2_adapter.launch.py | 适配层 launch |

---

## 附录 C：版本信息

- ROS2: Humble Hawksbill
- Nav2: Humble 版本
- RTAB-Map: Humble 版本
- Unitree SDK2: 最新版
- 目标硬件: GO2 Edu

---

**文档版本**: v2.0  
**最后更新**: 2026-05-09  
**作者**: GO2-EDU 项目组
