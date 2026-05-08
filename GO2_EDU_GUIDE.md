# GO2-EDU 操作指南

## 宇树 GO2 机器狗 + ROS2 Humble Nav2 + RMF 集成

本文档描述如何使用 GO2-EDU 项目实现 GO2 机器狗的自主建图、导航和 RMF 任务调度。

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
9. [RMF 任务调度](#9-rmf-任务调度)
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
│  ┌─────────────────┐    ┌─────────────────┐    ┌─────────────────────┐ │
│  │  unitree_go2_nav │    │ unitree_b2_manager│    │ Admin (Django)      │ │
│  │  (Nav2 + RTAB-Map)│    │ (RMF Gateway)    │    │ MQTT Bridge         │ │
│  │                  │    │                  │    │                     │ │
│  │  - RTAB-Map SLAM │    │ - FleetState     │    │ - 配置下发          │ │
│  │  - Nav2 导航     │    │ - PathRequest    │    │ - 状态上报          │ │
│  │  - TF 发布       │◄───│ - ModeRequest    │◄───│ - Mosquitto Bridge  │ │
│  │                  │    │                  │    │                     │ │
│  └────────┬────────┘    └────────┬────────┘    └─────────────────────┘ │
│           │                      │                                       │
│           │ /cmd_vel_smoothed    │ RMF Topics                            │
│           ▼                      ▼                                       │
│  ┌─────────────────────────────────────────────────────────────────────┐ │
│  │                    high_level_ctrl (Unitree SDK)                    │ │
│  │                    /api/sport/request → GO2 电机                     │ │
│  └─────────────────────────────────────────────────────────────────────┘ │
└─────────────────────────────────────────────────────────────────────────┘
                                    │
                                    │ WiFi / 有线网络
                                    ▼
                         ┌─────────────────────┐
                         │   GO2 机器狗         │
                         │   - L1 LiDAR        │
                         │   - IMU             │
                         │   - 电池            │
                         └─────────────────────┘
```

### 1.2 数据流

```
GO2 LiDAR (/utlidar/cloud_deskewed)
    │
    ├─► RTAB-Map SLAM ──► map→odom TF + /map (OccupancyGrid)
    │
    └─► pointcloud_to_laserscan ──► /scan (LaserScan)

GO2 Odometry (/utlidar/robot_odom)
    │
    └─► odomTfPublisher ──► odom→base_link TF + /odom topic

Nav2 导航:
  RMF PathRequest ──► Go2Nav2Robot ──► NavigateToPose Action
                                              │
                                              ▼
                              Nav2 Planner → /cmd_vel_smoothed
                                              │
                                              ▼
                              navToPose → nav_twist → high_level_ctrl
                                              │
                                              ▼
                                    Unitree Sport API → 电机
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
    ros-humble-pointcloud-to-laserscan \
    ros-humble-rmw-cyclonedds-cpp

# RMF (可选，用于 RMF 集成)
sudo apt install -y \
    ros-humble-rmf-fleet-msgs \
    ros-humble-rmf-task-msgs \
    ros-humble-rmf-dispenser-msgs \
    ros-humble-rmf-ingestor-msgs \
    ros-humble-rmf-workcell-msgs

# MQTT (用于 Admin 通信)
sudo apt install -y mosquitto mosquitto-clients
pip install paho-mqtt

# 其他工具
sudo apt install -y \
    python3-colcon-common-extensions \
    python3-rosdep \
    yaml-cpp-dev \
    nlohmann-json3-dev
```

### 3.4 安装 Unitree SDK2 (可选)

如果需要直接使用 Unitree SDK 控制机器狗：

```bash
cd ~/go2-edu
git clone https://github.com/unitreerobotics/unitree_sdk2.git unitree_sdk2-main
```

---

## 4. 项目结构

```
go2-edu/
├── unitree_go2_nav/              # ROS2 Nav2 导航包
│   ├── launch/
│   │   ├── mapping.launch.py     # 建图 launch
│   │   └── navigation.launch.py  # 导航 launch
│   ├── config/
│   │   ├── nav2_params.yaml      # Nav2 参数
│   │   └── mapping.rviz          # RViz 配置
│   ├── src/
│   │   ├── odomTf.cpp           # TF 发布节点
│   │   └── navToPose.cpp        # Nav2→Unitree 桥接
│   └── scripts/
│       └── save_map.sh          # 保存地图脚本
│
├── unitree_b2_manager/           # RMF Fleet Manager
│   ├── include/
│   │   └── unitree_b2_manager/
│   │       ├── go2_nav2_robot.hpp   # Nav2 GO2 接口
│   │       └── ...
│   ├── src/
│   │   ├── go2_nav2_robot.cpp   # Nav2 GO2 实现
│   │   └── gateway_manager.cpp  # RMF 网关
│   ├── scripts/
│   │   └── unitree_robot_manager.py  # MQTT 进程管理
│   └── config.yaml              # RMF Fleet 配置
│
├── go2_description/              # GO2 URDF 模型
│
└── GO2_EDU_GUIDE.md              # 本文档
```

---

## 5. 编译项目

### 5.1 编译 unitree_go2_nav

```bash
cd ~/go2-edu

# 创建工作空间
mkdir -p go2_nav_ws/src
cd go2_nav_ws/src

# 链接或复制项目
ln -s ~/go2-edu/unitree_go2_nav .
ln -s ~/go2-edu/go2_description .

# 编译
cd ~/go2-edu/go2_nav_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install

# 环境变量
echo "source ~/go2-edu/go2_nav_ws/install/setup.bash" >> ~/.bashrc
source install/setup.bash
```

### 5.2 编译 unitree_b2_manager

```bash
cd ~/go2-edu

# 创建工作空间
mkdir -p rmf_ws/src
cd rmf_ws/src

# 链接项目
ln -s ~/go2-edu/unitree_b2_manager .

# 编译
cd ~/go2-edu/rmf_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select unitree_b2_manager

# 环境变量
echo "source ~/go2-edu/rmf_ws/install/setup.bash" >> ~/.bashrc
source install/setup.bash
```

### 5.3 编译 unitree_ros2 (高层控制)

```bash
cd ~/go2-edu/unitree_go2_nav/unitree_ros2
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

---

## 6. 连接 GO2 机器狗

### 6.1 确认网络连通

```bash
ping 192.168.123.161
```

### 6.2 启动 Unitree 高层控制节点

**Terminal 1: Unitree SDK 高层控制**

```bash
cd ~/go2-edu/unitree_go2_nav/unitree_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash

# 启动高层控制 (接收 cmd_vel 驱动机器狗)
./install/unitree_ros2_example/bin/high_level_ctrl
```

成功后会看到：
```
[INFO] [high_level_ctrl]: Connected to GO2
[INFO] [high_level_ctrl]: Subscribing to nav_twist...
```

### 6.3 验证 Unitree 话题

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

---

## 7. 建图操作

### 7.1 启动建图

**Terminal 2: 启动 RTAB-Map SLAM**

```bash
cd ~/go2-edu/go2_nav_ws
source install/setup.bash

ros2 launch unitree_go2_nav mapping.launch.py
```

启动后会打开 RViz，显示：
- 点云数据
- 当前位姿
- 正在构建的地图

### 7.2 控制机器狗移动建图

**方法一：手柄控制**

使用 GO2 配套手柄控制机器狗行走。

**方法二：键盘控制**

```bash
# 新开 Terminal 3
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel_smoothed
```

**方法三：发布速度命令**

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
# Terminal 4: 保存地图
cd ~/go2-edu/unitree_go2_nav/scripts
chmod +x save_map.sh
./save_map.sh ~/maps my_office_map
```

或直接使用 Nav2 命令：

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

**Terminal 5: 启动 Nav2 导航**

```bash
cd ~/go2-edu/go2_nav_ws
source install/setup.bash

ros2 launch unitree_go2_nav navigation.launch.py
```

这会启动：
- RTAB-Map SLAM (定位)
- Nav2 导航栈
- RViz 可视化

### 8.2 在 RViz 中发送导航目标

1. 在 RViz 工具栏点击 **"2D Goal Pose"** 按钮
2. 在地图上点击并拖动设置目标位置和方向
3. 机器狗会自动规划路径并导航

### 8.3 通过命令行发送目标

```bash
# 发送 NavigateToPose 目标 (需要 Nav2)
ros2 topic pub /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}" --once
```

### 8.4 验证导航状态

```bash
# 查看 TF 树
ros2 run tf2_tools view_frames

# 查看当前位置
ros2 topic echo /robot_pose --once

# 查看 Nav2 状态
ros2 action list
ros2 action info /navigate_to_pose
```

---

## 9. RMF 任务调度

### 9.1 启动 RMF Fleet Manager

**Terminal 6: 启动 RMF 网关**

```bash
cd ~/go2-edu/rmf_ws
source install/setup.bash

ros2 run unitree_b2_manager unitree_b2_manager \
  --ros-args \
  -p robot_name:=go2_robot \
  -p fleet_name:=go2_nav2_fleet \
  -p robot_model:=go2_nav2 \
  -p level_name:=L1
```

### 9.2 启动 MQTT 进程管理器 (可选)

如果使用 Admin 系统进行远程配置：

**Terminal 7: 启动进程管理器**

```bash
cd ~/go2-edu/rmf_ws
source install/setup.bash

ros2 run unitree_b2_manager unitree_robot_manager.py \
  --ros-args -p sn:=GO2_001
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
1. 高层控制 (Terminal 1)
   └─ ./install/unitree_ros2_example/bin/high_level_ctrl

2. Nav2 导航 (Terminal 2)
   └─ ros2 launch unitree_go2_nav navigation.launch.py

3. RMF 网关 (Terminal 3)
   └─ ros2 run unitree_b2_manager unitree_b2_manager -p robot_model:=go2_nav2

4. MQTT 管理器 (Terminal 4, 可选)
   └─ ros2 run unitree_b2_manager unitree_robot_manager.py -p sn:=GO2_001

5. Admin 服务 (Terminal 5, 可选)
   └─ python manage.py runserver 0.0.0.0:9001
```

---

## 10. 配置说明

### 10.1 Nav2 参数配置

文件：`unitree_go2_nav/config/nav2_params.yaml`

关键参数：

```yaml
controller_server:
  ros__parameters:
    controller_frequency: 20.0
    FollowPath:
      plugin: "dwb_core::DWBLocalPlanner"
      vx_max: 0.5      # 最大前进速度 (m/s)
      vx_min: -0.35    # 最大后退速度
      wz_max: 1.0      # 最大角速度 (rad/s)

local_costmap:
  local_costmap:
    ros__parameters:
      robot_radius: 0.25      # 机器人半径 (m)
      inflation_radius: 0.55  # 膨胀半径 (m)

global_costmap:
  global_costmap:
    ros__parameters:
      robot_radius: 0.25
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
- 确认 /scan 话题有数据
- 检查 pointcloud_to_laserscan 节点

#### 问题 4：地图质量差

**解决方案：**
- 降低移动速度
- 增加 RTAB-Map 分辨率
- 调整 LiDAR 高度过滤参数

### 11.2 日志级别调整

```bash
# 调整节点日志级别
ros2 run unitree_go2_nav odomTfPublisher --ros-args --log-level debug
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
| `/scan` | sensor_msgs/LaserScan | 点云转换的 2D 激光 |
| `/tf` | tf2_msgs/TFMessage | 坐标变换 |
| `/robot_pose` | geometry_msgs/PoseStamped | 机器人位姿 |

### 12.4 RMF 话题

| 话题 | 类型 | 说明 |
|------|------|------|
| `/fleet_states` | rmf_fleet_msgs/FleetState | 车队状态 |
| `/robot_path_requests` | rmf_fleet_msgs/PathRequest | 路径请求 |
| `/robot_mode_requests` | rmf_fleet_msgs/ModeRequest | 模式请求 |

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
ros2 launch unitree_go2_nav mapping.launch.py

# === 保存地图 ===
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map

# === 导航 ===
ros2 launch unitree_go2_nav navigation.launch.py

# === 高层控制 ===
./install/unitree_ros2_example/bin/high_level_ctrl

# === RMF 网关 ===
ros2 run unitree_b2_manager unitree_b2_manager \
  -p robot_model:=go2_nav2 \
  -p fleet_name:=go2_nav2_fleet

# === MQTT 管理器 ===
ros2 run unitree_b2_manager unitree_robot_manager.py -p sn:=GO2_001

# === 查看话题 ===
ros2 topic list
ros2 topic hz /utlidar/cloud_deskewed
ros2 topic echo /fleet_states

# === TF 调试 ===
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo map base_link
```

---

## 附录 B：文件清单

| 目录 | 文件 | 用途 |
|------|------|------|
| `unitree_go2_nav/launch/` | mapping.launch.py | 建图启动文件 |
| | navigation.launch.py | 导航启动文件 |
| `unitree_go2_nav/config/` | nav2_params.yaml | Nav2 参数 |
| | mapping.rviz | RViz 配置 |
| `unitree_go2_nav/src/` | odomTf.cpp | TF 发布节点 |
| | navToPose.cpp | 速度桥接节点 |
| `unitree_go2_nav/scripts/` | save_map.sh | 地图保存脚本 |
| `unitree_b2_manager/src/` | go2_nav2_robot.cpp | Nav2 GO2 接口 |
| | gateway_manager.cpp | RMF 网关 |
| `unitree_b2_manager/scripts/` | unitree_robot_manager.py | MQTT 进程管理 |
| `unitree_b2_manager/` | config.yaml | RMF Fleet 配置 |

---

## 附录 C：版本信息

- ROS2: Humble Hawksbill
- Nav2: Humble 版本
- RTAB-Map: Humble 版本
- Unitree SDK2: 最新版
- 目标硬件: GO2 Edu

---

**文档版本**: v1.0  
**最后更新**: 2025-05-08  
**作者**: GO2-EDU 项目组
