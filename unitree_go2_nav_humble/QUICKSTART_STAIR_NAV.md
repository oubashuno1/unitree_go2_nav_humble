# Quick Start - Stair Navigation (Unitree Go2)

**ROS2 Humble | v1.0.0**

---

## Prerequisites

- [ ] ROS 2 Humble + Unitree SDK2 + Nav2 installed
- [ ] Stair policy model downloaded (`~/go2_stair_models/stair_policy_v1.0.pth`)
- [ ] Go2 robot with Lidar connected

---

## 5-Minute Setup

**1. Build** (2 min)
```bash
cd ~/unitree_ws && colcon build --packages-select unitree_go2_nav_humble
source install/setup.bash
```

**2. Set Env** (1 min)
```bash
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GOModel_PATH=~/go2_stair_models/stair_policy_v1.0.pth
```

**3. Verify Lidar** (1 min)
```bash
ros2 topic hz /utlidar/cloud_deskewed  # Should show > 10 hz
```

**4. Test Detection** (1 min)
```bash
ros2 topic echo /stair_detection/status --once
```

---

## First Test Command

```bash
# With Nav2
ros2 launch unitree_go2_nav_humble stair_navigation.launch.py \
  use_sim_time:=false model_path:=~/go2_stair_models/stair_policy_v1.0.pth

# Standalone (no Nav2)
ros2 launch unitree_go2_nav_humble stair_navigation.launch.py \
  standalone_mode:=true use_sim_time:=false
```

---

## Common Commands

| Task | Command |
|------|---------|
| Launch | `ros2 launch unitree_go2_nav_humble stair_navigation.launch.py` |
| Test Detection | `ros2 topic echo /stair_detection/status` |
| Trigger | `ros2 service call /stair_detection/trigger std_srvs/srv/Trigger {}` |
| Set RL Mode | `ros2 service call /navigation_mode/set std_srvs/srv/Trigger "{mode: 'rl_stair'}"` |
| Check Mode | `ros2 topic echo /navigation_mode/status` |
| Emergency Stop | `ros2 topic pub /emergency_stop std_msgs/Bool "data: true"` |
| Reset Mode | `ros2 service call /navigation_mode/reset std_srvs/Empty {}` |

### Key Topics
- `/stair_detection/status` - Detection confidence
- `/stair_detection/stairs` - Detected stair info
- `/navigation_mode/status` - Current mode (idle/rl_stair/manual)

---

## Quick Troubleshooting

**1. Model Not Loading**
```bash
ls -la ~/go2_stair_models/stair_policy_v1.0.pth  # Re-download if corrupted
```

**2. Stairs Not Detected**
```bash
ros2 topic hz /utlidar/cloud_deskewed  # Check lidar data
# Fix: ros2 param set /stair_detector detection_threshold 0.60
# Ensure stairs within 0.5-5m range
```

**3. Mode Switch Failed**
```bash
ros2 node list | grep mode_manager  # Check nodes running
# Fix: ros2 service call /navigation_mode/reset std_srvs/Empty {}
# Or restart system if persistent
```

---

**Before First Run:** Robot inspected, Lidar clean, Battery > 50%, Emergency stop accessible.

**Full Guide:** See `STAIR_NAVIGATION_GUIDE.md`