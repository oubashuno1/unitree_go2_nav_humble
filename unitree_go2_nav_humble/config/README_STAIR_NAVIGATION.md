# Stair Navigation for Unitree GO2

Configuration and usage guide for the RL-based stair navigation system.

## Overview

The stair navigation system uses a learned policy to traverse stairs. It requires point cloud data from the robot's lidar sensor and integrates with the navigation mode manager.

## Installation

### RL Dependencies

```bash
# Install PyTorch (CPU or GPU version based on your system)
pip install torch

# Install supporting libraries
pip install numpy pyyaml
```

### Model Requirements

Place your trained RL model at:
```
config/stairs.pt
```

The model should accept lidar point cloud data and output joint velocity commands.

## Usage

### Launching Stair Navigation

1. Start the robot's base drivers:
```bash
ros2 launch unitree_go2_nav_humble robot.launch.py
```

2. Start navigation stack with stair detection:
```bash
ros2 launch unitree_go2_nav_humble nav2_humble.launch.py
```

3. Enable stair navigation mode (via CLI or API):
```bash
ros2 service call /navigation_mode/set_mode std_srvs/srv/Trigger "{mode: 'stair_climb'}"
```

### Loading Parameters

The stair navigation parameters are loaded via:

```bash
ros2 param load /stair_detector config/stair_navigation_params.yaml
```

Or include in launch file:

```yaml
node_params:
  - param_file: "config/stair_navigation_params.yaml"
```

## Parameter Tuning

### Stair Detection

| Parameter | Default | Description |
|-----------|---------|-------------|
| `min_steps` | 3 | Minimum consecutive steps to detect as stair |
| `step_height_min/max` | 0.12/0.25 | Expected stair rise (meters) |
| `step_depth_min/max` | 0.25/0.40 | Expected stair run (meters) |
| `stair_width_min` | 0.8 | Minimum stair width (meters) |
| `detection_frequency` | 5.0 | How often to update detection (Hz) |

**Tuning Tips**:
- For taller stairs, increase `step_height_max`
- For deeper stairs, increase `step_depth_max`
- For wider stairs, increase `stair_width_min`

### Navigation Mode Manager

| Parameter | Default | Description |
|-----------|---------|-------------|
| `stair_approach_distance` | 1.0 | Distance to stop before stairs |
| `transition_timeout` | 10.0 | Max time to switch modes (s) |
| `min_battery_for_stairs` | 30.0 | Minimum battery to attempt stairs (%) |
| `max_velocity_for_transition` | 0.3 | Max speed during transition (m/s) |

**Tuning Tips**:
- Decrease `stair_approach_distance` for tighter spaces
- Increase `transition_timeout` if mode switching is slow

### RL Navigation

| Parameter | Default | Description |
|-----------|---------|-------------|
| `model_path` | "config/stairs.pt" | Path to policy model |
| `policy_rate` | 50.0 | Policy update frequency (Hz) |
| `motor_rate` | 500.0 | Motor control frequency (Hz) |
| `kp_factor` | 1.0 | Proportional velocity gain |
| `kd_factor` | 1.0 | Derivative velocity gain |
| `max_step_rad` | 0.1 | Max angular step per cycle |
| `command_timeout` | 0.5 | Command response timeout (s) |

**Tuning Tips**:
- Increase `kp_factor` for more responsive tracking
- Increase `kd_factor` for better damping
- Decrease `max_step_rad` for smoother but slower movement

## Safety Guidelines

1. **Battery Check**: Never attempt stair navigation below 30% battery
2. **Initial Testing**: Always test with a spotter present
3. **Emergency Stop**: Keep remote kill switch accessible
4. **Step Detection**: Verify stair detection before each attempt
5. **Velocity Limits**: Keep transition speed below 0.3 m/s

## Troubleshooting

### Stair detection not working

- Check point cloud topic: `/utlidar/cloud_deskewed`
- Verify lidar is publishing data: `ros2 topic hz /utlidar/cloud_deskewed`
- Adjust step height/depth ranges if stairs are non-standard

### Mode transition failing

- Increase `transition_timeout` if system is slow
- Check battery level is above `min_battery_for_stairs`
- Verify no obstacles blocking transition path

### RL policy not responding

- Verify model file exists at `config/stairs.pt`
- Check that policy rate and motor rate are properly set
- Increase `command_timeout` if network latency is high

### Robot oscillating or unstable

- Reduce `kp_factor` and `kd_factor`
- Decrease `max_step_rad`
- Check that stair detection parameters match actual stairs

## Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/stair_detector/stairs_detected` | Bool | Whether stairs are currently detected |
| `/stair_detector/stair_pose` | Pose | Pose of detected stair centroid |
| `/rl_navigation/cmd_vel` | Twist | Velocity commands from RL policy |