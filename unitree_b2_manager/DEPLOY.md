# 开发板部署清单

## 1. 环境准备

### 安装 Mosquitto

```bash
sudo apt-get update
sudo apt-get install -y mosquitto mosquitto-clients
```

### 安装 Python 依赖

```bash
pip install paho-mqtt
```

### 验证 Mosquitto 运行

```bash
sudo systemctl status mosquitto
mosquitto_sub -t '#' -v  # 测试本地订阅
```

## 2. 组件启动顺序

### 启动时序

1. `sudo systemctl start mosquitto` (如未自动启动)
2. `ros2 run unitree_b2_manager unitree_robot_manager.py --ros-args -p sn:=ROBOT_SN_001`
   (或: `ros2 launch unitree_b2_manager unitree_b2_adapter.launch.py sn:=ROBOT_SN_001`)
3. Admin: `python manage.py runserver 0.0.0.0:9001`

### Admin 配置 Token

1. 浏览器打开 `http://localhost:9001/mqtt/register`
2. 输入 Token，填写设备位置
3. 点击保存
4. Admin 自动连接本地 Mosquitto (`localhost:1883`)
5. Admin 自动生成 `/etc/mosquitto/mosquitto.conf` (含 bridge 配置)
6. Admin 自动注册到云端 (通过 Mosquitto bridge)

## 3. 验证

### 检查 Mosquitto 本地通信

```bash
mosquitto_sub -t 'local/#' -v
```

### 检查 Mosquitto Bridge 状态

```bash
sudo tail -f /var/log/mosquitto/mosquitto.log
```

### 检查 fleet_adapter 日志

```text
# 在 fleet_adapter 终端查看 ROS2 日志
# 应看到: "MQTT client connected to localhost:1883"
# 应看到: "MQTT connected, subscribed to local/ROBOT_SN_001/config"
```

### 云端下发配置测试

```text
# 云端发送 mType=5 到 config/ROBOT_SN_001
# Admin 自动下载 YAML -> 转发 local/ROBOT_SN_001/config
# fleet_adapter 接收后启动 C++ unitree_b2_manager
# fleet_adapter 回复 local/ROBOT_SN_001/response
# Admin 回复 config/response 到云端
```

### 检查 unitree_b2_manager 进程

```bash
ps aux | grep unitree_b2_manager
```

## 4. 故障排查

| 现象 | 可能原因 | 解决 |
|------|---------|------|
| Admin 无法连接 MQTT | Mosquitto 未启动 | `sudo systemctl start mosquitto` |
| 云端配置收不到 | `mosquitto.conf` bridge 未生成 | Admin 重新保存 Token |
| fleet_adapter 无法启动 C++ | ros2 环境未 source | `source /opt/ros/humble/setup.bash` |
| 配置下发后无响应 | fleet_adapter MQTT 未连接 | 检查 fleet_adapter 日志 |
| 地图文件不存在 | Admin YAML 下载失败 | 检查 `config.json` mapDir 路径 |
