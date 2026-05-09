# Unitree Go2-edu 到货后的操作手册（ROS 2 Humble / Nav2 / RTAB-Map / RMF 地图）

本文面向现场调试：机器狗到货后，接上开发板/工控机，从环境检查、编译、连通性验证、建图、导出 `pgm + yaml`、导航测试到排障。

## 0. 当前软件架构

```text
RMF / 任务系统 / unitree_b2_manager
  ↓ NavigateToPose / waypoint
Nav2
  ↓ /cmd_vel_smoothed
unitree_go2_nav_humble/navToPose
  ↓ nav_twist
unitree_go2_nav_humble/high_level_ctrl
  ↓ /api/sport/request
Unitree ROS2 bridge / SDK
  ↓
Go2-edu
```

建图/定位链路：

```text
Go2 lidar/odom
  ↓ /utlidar/cloud_deskewed + /utlidar/robot_odom
RTAB-Map
  ↓ /map + rtabmap.db
Nav2 map_saver
  ↓
site_map.pgm + site_map.yaml
```

## 1. 机器狗和开发板上电前检查

### 1.1 硬件检查

1. Go2 电量充足。
2. 开发板/工控机电源稳定。
3. 开发板与 Go2 在同一网络：有线网口或 Wi-Fi。
4. 现场留出安全空间，第一次运动测试不要靠近人和障碍物。
5. 确认可随时急停/遥控接管。

### 1.2 系统假设

推荐环境：

```text
Ubuntu 22.04
ROS 2 Humble
CycloneDDS
```

检查系统：

```bash
lsb_release -a
```

检查 ROS：

```bash
ls /opt/ros
source /opt/ros/humble/setup.bash
ros2 --version
```

## 2. 安装基础依赖

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-nav2-map-server \
  ros-humble-rtabmap-ros \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-joint-state-publisher \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-tf2-tools
```

设置 CycloneDDS：

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

建议写进 `~/.bashrc`：

```bash
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' >> ~/.bashrc
```

重新打开终端或执行：

```bash
source ~/.bashrc
```

## 3. 工作区准备

假设代码在：

```text
~/go2-edu
```

进入工作区：

```bash
cd ~/go2-edu
```

确认目录：

```bash
ls
```

应至少看到：

```text
unitree_go2_nav/
unitree_go2_nav_humble/
```

其中：

```text
unitree_go2_nav/                              # 原版/参考项目
unitree_go2_nav/go2_description/              # Go2 机器人模型
unitree_go2_nav/unitree_go2_nav_interfaces/   # nav_twist 自定义消息
unitree_go2_nav/unitree_ros2/cyclonedds_ws/unitree/unitree_api/
unitree_go2_nav/unitree_ros2/cyclonedds_ws/unitree/unitree_go/
unitree_go2_nav_humble/                       # Humble 导航包
```

## 4. 编译

### 4.1 推荐编译命令

在 `~/go2-edu` 下执行：

```bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

colcon build --symlink-install \
  --packages-select \
    unitree_api \
    unitree_go \
    unitree_go2_nav_interfaces \
    go2_description \
    unitree_go2_nav_humble
```

编译完成后：

```bash
source install/setup.bash
```

### 4.2 每个终端都要执行

每打开一个新终端：

```bash
cd ~/go2-edu
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

可以添加别名：

```bash
echo 'alias go2env="cd ~/go2-edu && source /opt/ros/humble/setup.bash && source install/setup.bash && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"' >> ~/.bashrc
```

之后新终端可直接：

```bash
go2env
```

## 5. 连接 Go2 后的第一轮检查

### 5.1 检查网络

查看本机 IP：

```bash
ip addr
```

确认能 ping 到机器狗或机器狗开发板 IP：

```bash
ping <GO2_IP>
```

说明：`<GO2_IP>` 需要换成现场实际 IP。

### 5.2 启动 Unitree ROS2 bridge / SDK

这一步取决于你们最终使用的 Unitree 官方启动方式。原则是：必须先让 ROS2 中出现 Unitree 的话题。

启动后，检查 topic：

```bash
ros2 topic list
```

重点确认是否存在：

```text
/api/sport/request
/utlidar/robot_odom
/utlidar/cloud_deskewed
sportmodestate
```

如果 topic 名不一样，后续 launch 要用参数覆盖。

### 5.3 检查 odom

```bash
ros2 topic echo /utlidar/robot_odom --once
```

功能：确认 Go2 里程计是否在发布。

### 5.4 检查点云

```bash
ros2 topic echo /utlidar/cloud_deskewed --once
```

功能：确认雷达/点云是否在发布。

查看频率：

```bash
ros2 topic hz /utlidar/cloud_deskewed
```

### 5.5 检查 Unitree sport 状态

```bash
ros2 topic echo sportmodestate --once
```

功能：确认 Unitree sport mode 状态是否正常。

## 6. 安全的 SDK wrapper 测试

先不要直接启动完整导航，先只验证 `high_level_ctrl` 的输出链路。

### 6.1 启动 wrapper

终端 A：

```bash
go2env
ros2 run unitree_go2_nav_humble high_level_ctrl
```

功能：订阅 `nav_twist`，发布 `/api/sport/request`。

### 6.2 观察 SDK 请求

终端 B：

```bash
go2env
ros2 topic echo /api/sport/request
```

功能：确认 wrapper 正在向 Unitree bridge 发运动请求。

### 6.3 手动发布零速度

终端 C：

```bash
go2env
ros2 topic pub --once /nav_twist unitree_go2_nav_interfaces/msg/NavToPose "{x: 0.0, y: 0.0, yaw: 0.0}"
```

功能：让 wrapper 发送 `StopMove`。

### 6.4 小速度测试，务必留安全空间

```bash
ros2 topic pub --once /nav_twist unitree_go2_nav_interfaces/msg/NavToPose "{x: 0.05, y: 0.0, yaw: 0.0}"
```

功能：发送很小的前进速度。

如果机器狗不动，检查：

```bash
ros2 topic echo /api/sport/request --once
ros2 topic info /api/sport/request
```

停止：

```bash
ros2 topic pub --once /nav_twist unitree_go2_nav_interfaces/msg/NavToPose "{x: 0.0, y: 0.0, yaw: 0.0}"
```

## 7. 建图流程：RTAB-Map 生成 db 和 /map

### 7.1 创建地图目录

```bash
mkdir -p ~/maps
```

### 7.2 启动建图

```bash
go2env
ros2 launch unitree_go2_nav_humble mapping_humble.launch.py \
  database_path:=$HOME/maps/go2_rtabmap.db \
  use_rviz:=true
```

功能：

- 启动 Go2 robot description；
- 启动 `odomTfPublisher`；
- 启动 RTAB-Map SLAM；
- 订阅 `/utlidar/robot_odom`；
- 订阅 `/utlidar/cloud_deskewed`；
- 发布 `/map`；
- 保存 `$HOME/maps/go2_rtabmap.db`。

如果现场话题不同：

```bash
ros2 launch unitree_go2_nav_humble mapping_humble.launch.py \
  database_path:=$HOME/maps/go2_rtabmap.db \
  odom_topic:=/实际/odom \
  scan_cloud_topic:=/实际/cloud \
  use_rviz:=true
```

### 7.3 建图时检查

```bash
ros2 topic list | grep map
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_link
```

功能：

- `/map` 是否存在；
- `map -> odom` 是否由 RTAB-Map 发布；
- `odom -> base_link` 是否由 `odomTfPublisher` 发布。

### 7.4 建图建议

1. 先低速走完整场地边界。
2. 再走主要通道。
3. 避免快速旋转和快速奔跑。
4. 建图时尽量不要多人在雷达前来回走。
5. 如果地图漂移严重，先检查 TF 和 odom 质量。

## 8. 导出 RMF / Nav2 用的 pgm + yaml

建图 launch 保持运行，另开一个终端：

```bash
go2env
ros2 run nav2_map_server map_saver_cli \
  -f $HOME/maps/site_map \
  --ros-args -p map_subscribe_transient_local:=true
```

功能：把 RTAB-Map 发布的 `/map` 保存成：

```text
~/maps/site_map.pgm
~/maps/site_map.yaml
```

检查文件：

```bash
ls -lh ~/maps/site_map.*
```

查看 yaml：

```bash
python3 - <<'PY'
from pathlib import Path
print(Path.home().joinpath('maps/site_map.yaml').read_text())
PY
```

这个 `pgm + yaml` 后续给：

- Nav2 静态地图；
- RMF traffic-editor / building_map 画 lanes 和 waypoints。

## 9. 定位模式测试

有了 `go2_rtabmap.db` 后，测试定位：

```bash
go2env
ros2 launch unitree_go2_nav_humble localization_humble.launch.py \
  database_path:=$HOME/maps/go2_rtabmap.db \
  use_rviz:=true
```

功能：

- 加载 RTAB-Map db；
- `Mem/IncrementalMemory=false`，不再增量建图；
- 发布 `map -> odom`；
- 发布 `/map`。

检查：

```bash
ros2 topic echo /map --once
ros2 run tf2_ros tf2_echo map base_link
```

## 10. Nav2 导航测试

### 10.1 先启动不发运动请求的 Nav2

第一次建议先不启动 Unitree wrapper，避免误动：

```bash
go2env
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py \
  database_path:=$HOME/maps/go2_rtabmap.db \
  use_nav2_rviz:=true \
  start_unitree_wrapper:=false
```

功能：

- 启动 RTAB-Map localization；
- 启动 Nav2；
- 启动 RViz；
- 启动 `navToPose`；
- 不启动 `high_level_ctrl`，所以不会向 Go2 发 `/api/sport/request`。

在 RViz 中点 `Nav2 Goal`，观察：

```bash
ros2 topic echo /cmd_vel_smoothed
ros2 topic echo /nav_twist
```

确认 Nav2 能规划并输出速度。

### 10.2 启动完整导航

确认安全后：

```bash
go2env
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py \
  database_path:=$HOME/maps/go2_rtabmap.db \
  use_nav2_rviz:=true \
  start_unitree_wrapper:=true
```

功能：完整启动：

```text
RTAB-Map localization
Nav2
navToPose
high_level_ctrl
```

在 RViz 中点击目标点，机器狗应开始移动。

### 10.3 取消导航

RViz 中点击 Cancel，或命令行取消 action：

```bash
ros2 action list | grep navigate
```

常用 Nav2 action：

```text
/navigate_to_pose
```

## 11. 命令行发送 Nav2 目标

不通过 RViz，也可以命令行发目标：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{
  pose: {
    header: {frame_id: 'map'},
    pose: {
      position: {x: 1.0, y: 0.0, z: 0.0},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  }
}"
```

功能：让机器人导航到 `map` 坐标系下 `(1.0, 0.0)`。

## 12. 和 RMF / unitree_b2_manager 的对接

建议对接方式：

```text
RMF task / mqtt config
  ↓
unitree_b2_manager
  ↓ NavigateToPose action
Nav2 /navigate_to_pose
```

`unitree_b2_manager` 不建议直接发 `/api/sport/request`，而是发 Nav2 goal。

对接前检查：

```bash
ros2 action list
ros2 action info /navigate_to_pose
ros2 topic echo /amcl_pose
ros2 topic echo /tf
```

如果你们不用 AMCL，而是 RTAB-Map localization，则重点看：

```bash
ros2 run tf2_ros tf2_echo map base_link
```

## 13. 常用命令速查

### 环境

```bash
go2env
```

进入工作区并 source ROS/Humble 包。

### 编译

```bash
colcon build --symlink-install --packages-select unitree_api unitree_go unitree_go2_nav_interfaces go2_description unitree_go2_nav_humble
```

编译需要的包。

### topic 列表

```bash
ros2 topic list
```

查看当前 ROS2 话题。

### 查看某个 topic 数据

```bash
ros2 topic echo /utlidar/robot_odom --once
```

只打印一条 odom。

### 查看 topic 频率

```bash
ros2 topic hz /utlidar/cloud_deskewed
```

检查点云频率。

### 查看 TF

```bash
ros2 run tf2_ros tf2_echo map base_link
```

检查定位是否连通。

### 查看节点

```bash
ros2 node list
```

查看节点是否启动。

### 查看 Nav2 action

```bash
ros2 action list
ros2 action info /navigate_to_pose
```

检查 Nav2 action server。

### 启动建图

```bash
ros2 launch unitree_go2_nav_humble mapping_humble.launch.py database_path:=$HOME/maps/go2_rtabmap.db use_rviz:=true
```

### 保存 pgm + yaml

```bash
ros2 run nav2_map_server map_saver_cli -f $HOME/maps/site_map --ros-args -p map_subscribe_transient_local:=true
```

### 启动完整导航

```bash
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py database_path:=$HOME/maps/go2_rtabmap.db use_nav2_rviz:=true
```

## 14. 常见问题排查

### 14.1 看不到 Go2 话题

检查：

```bash
echo $RMW_IMPLEMENTATION
ros2 topic list
```

应为：

```text
rmw_cyclonedds_cpp
```

如果不是：

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

还要确认 Unitree bridge 已启动、网络通。

### 14.2 有 `/api/sport/request`，但机器狗不动

检查：

```bash
ros2 topic echo /api/sport/request --once
ros2 topic echo sportmodestate --once
```

可能原因：

1. Go2 不在可运动模式；
2. 遥控器未允许高层控制；
3. Unitree bridge 没有真正连接到机器人；
4. `/api/sport/request` topic 名不匹配；
5. 机器人处于保护/急停状态。

### 14.3 RTAB-Map 不出 `/map`

检查：

```bash
ros2 topic echo /utlidar/robot_odom --once
ros2 topic echo /utlidar/cloud_deskewed --once
ros2 run tf2_ros tf2_echo odom base_link
```

常见原因：

1. odom 或点云 topic 名不对；
2. TF 缺失；
3. 点云 frame 和 `base_link` 没有连接；
4. 时间戳不一致。

### 14.4 Nav2 不输出 `/cmd_vel_smoothed`

检查：

```bash
ros2 node list
ros2 action info /navigate_to_pose
ros2 topic echo /local_costmap/costmap --once
ros2 run tf2_ros tf2_echo map base_link
```

常见原因：

1. Nav2 lifecycle 没激活；
2. 没有 `map -> odom -> base_link`；
3. costmap 没收到地图/障碍物；
4. goal 不在可通行区域。

### 14.5 地图导出失败

检查 `/map`：

```bash
ros2 topic echo /map --once
```

如果没有 `/map`，先解决 RTAB-Map。

如果 `/map` 有但保存失败，尝试：

```bash
ros2 run nav2_map_server map_saver_cli \
  -f $HOME/maps/site_map \
  --ros-args -p map_subscribe_transient_local:=true
```

## 15. 现场调参优先级

优先调这些：

1. `nav2_humble_params.yaml` 中速度：
   - `max_vel_x`
   - `max_vel_y`
   - `max_vel_theta`
   - `max_velocity`
2. `robot_radius`。
3. local/global costmap 的点云高度过滤。
4. RTAB-Map 的 `Grid/*` 和 ICP 参数。
5. `high_level_ctrl` 的：
   - `max_vx`
   - `max_vy`
   - `max_vyaw`
   - `command_timeout_s`

## 16. 最小验收标准

### 建图验收

```text
有 go2_rtabmap.db
有 /map
能导出 site_map.pgm + site_map.yaml
地图尺度和现场基本一致
```

### 导航验收

```text
map -> odom -> base_link TF 连通
Nav2 action server 存在
RViz 点目标后有 /cmd_vel_smoothed
navToPose 发布 nav_twist
high_level_ctrl 发布 /api/sport/request
Go2 能低速到达目标点
```

### RMF 对接验收

```text
RMF waypoint 坐标能转换到 Nav2 map 坐标
unitree_b2_manager 能发送 NavigateToPose
任务状态能根据 Nav2 action result 回报
失败/取消/急停状态能正确处理
```
