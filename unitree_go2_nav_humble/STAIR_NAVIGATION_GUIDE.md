# Unitree Go2 Stair Navigation Guide

**Version**: 1.0.0
**ROS2 Distribution**: Humble
**Last Updated**: 2026-05-10

---

## Table of Contents

1. [Overview](#1-overview)
2. [Installation](#2-installation)
3. [Quick Start](#3-quick-start)
4. [Usage Guide](#4-usage-guide)
5. [Integration with Nav2](#5-integration-with-nav2)
6. [Configuration](#6-configuration)
7. [Testing](#7-testing)
8. [Troubleshooting](#8-troubleshooting)
9. [Safety Guidelines](#9-safety-guidelines)
10. [API Reference](#10-api-reference)
11. [Examples](#11-examples)
12. [Performance Tuning](#12-performance-tuning)
13. [FAQ](#13-faq)
14. [References](#14-references)
15. [Changelog](#15-changelog)

---

## 1. Overview

### 1.1 What is Stair Navigation

Stair navigation is a specialized capability for the Unitree Go2 quadruped robot that enables autonomous climbing and descending of stairs. This feature combines computer vision-based stair detection with reinforcement learning (RL) policies trained for stair traversal.

```
┌─────────────────────────────────────────────────────────────────────────┐
│                     STAIR NAVIGATION ARCHITECTURE                       │
└─────────────────────────────────────────────────────────────────────────┘

    ┌──────────────────┐        ┌──────────────────┐        ┌──────────────────┐
    │   Lidar Sensor   │───────▶│ Stair Detection │───────▶│  Mode Manager    │
    │  /utlidar/cloud  │        │     Node        │        │                  │
    └──────────────────┘        └──────────────────┘        └────────┬─────────┘
                                                                    │
                              ┌──────────────────┐                  │
                              │   RL Policy      │◀─────────────────┤
                              │   (Stair Nav)    │                  │
                              └────────┬─────────┘                  │
                                       │                            ▼
    ┌──────────────────┐        ┌──────┴─────────┐        ┌──────────────────┐
    │   Nav2 Planner   │───────▶│  navToPose     │───────▶│ high_level_ctrl │
    │                  │        │     Node       │        │                  │
    └──────────────────┘        └─────────────────┘        └────────┬─────────┘
                                                                    │
                                                                    ▼
                                                            ┌──────────────────┐
                                                            │  Unitree SDK2    │
                                                            │  /api/sport/...   │
                                                            └────────┬─────────┘
                                                                    │
                                                                    ▼
                                                            ┌──────────────────┐
                                                            │     Go2 Robot    │
                                                            └──────────────────┘
```

### 1.2 Key Features

- **Real-time Stair Detection**: Point cloud-based stair recognition using geometric features
- **RL-Based Control Policy**: Pre-trained reinforcement learning model for stable stair climbing
- **Mode Switching**: Seamless transition between standard Nav2 navigation and stair-specific modes
- **Safety Monitoring**: Built-in safety checks and emergency stop capabilities
- **Nav2 Integration**: Full compatibility with existing ROS 2 Humble navigation stack

### 1.3 System Architecture

The stair navigation system consists of several interconnected components:

| Component | Description | Package |
|-----------|-------------|---------|
| Stair Detector | Detects stairs from point cloud data | `unitree_go2_nav_humble` |
| RL Policy Node | Runs the trained neural network policy | `stair_navigation_rl` |
| Mode Manager | Handles navigation mode transitions | `unitree_go2_nav_humble` |
| navToPose | High-level navigation command converter | `unitree_go2_nav_humble` |
| high_level_ctrl | Low-level sport mode interface | `unitree_go2_nav_humble` |

### 1.4 Hardware Requirements

- **Robot**: Unitree Go2 quadruped robot
- **Lidar**: Unitree Lidar (UTLidar) - `/utlidar/cloud_deskewed` topic
- **Odometry**: Robot odometry from lidar - `/utlidar/robot_odom` topic
- **Computing**: On-board computer with ROS 2 Humble

### 1.5 Software Requirements

- ROS 2 Humble (Desktop or Base)
- Unitree SDK2 (sport mode API)
- Nav2 navigation stack
- RTAB-Map for localization (optional for standalone mode)

---

## 2. Installation

### 2.1 Prerequisites

#### 2.1.1 ROS 2 Humble

Ensure ROS 2 Humble is installed:

```bash
# Check ROS 2 installation
ros2 --version

# If not installed, follow: https://docs.ros.org/en/humble/Installation.html
```

#### 2.1.2 Unitree SDK2

Install Unitree SDK2 dependencies:

```bash
# Install Unitree SDK2 wrapper packages
sudo apt install ros-humble-unitree-api ros-humble-unitree-go

# Or build from source if using custom SDK
cd ~/unitree_ws && git clone https://github.com/unitreerobotics/unitree_ros2.git
```

#### 2.1.3 Dependencies List

```bash
# Install all required dependencies
sudo apt install \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-rtabmap-ros \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-joint-state-publisher \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-sensor-msgs \
  ros-humble-geometry-msgs \
  ros-humble-nav-msgs \
  ros-humble-std-srvs \
  python3-colcon-pkg-config \
  python3-colcon-core
```

### 2.2 Step-by-Step Installation

#### 2.2.1 Install RL Dependencies

```bash
# Create a virtual environment (recommended)
python3 -m venv ~/stair_nav_venv
source ~/stair_nav_venv/bin/activate

# Install PyTorch (CPU version for robot, GPU for training)
pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cpu

# Install RL framework dependencies
pip install stable-baselines3 gymnasium tensorboard

# Install point cloud processing
pip install open3d scipy scikit-learn
```

#### 2.2.2 Download Pre-trained Model

```bash
# Create model directory
mkdir -p ~/go2_stair_models

# Download pre-trained model (replace with actual model URL)
# Model version: stair_policy_v1.0.pth
wget -O ~/go2_stair_models/stair_policy_v1.0.pth \
  https://example.com/models/stair_policy_v1.0.pth

# Verify model checksum
sha256sum ~/go2_stair_models/stair_policy_v1.0.pth
```

> **Important**: Obtain the model file from the official Unitree repository or training pipeline. Contact Unitree support for model access if the download link is unavailable.

#### 2.2.3 Build the Package

```bash
# Navigate to workspace
cd ~/go2_ws

# Build all dependencies first
colcon build --packages-select \
  unitree_go2_nav_interfaces \
  go2_description \
  unitree_api \
  unitree_go \
  unitree_hg

# Build main navigation package
colcon build --packages-select unitree_go2_nav_humble

# Source the workspace
source ~/go2_ws/install/setup.bash
```

#### 2.2.4 Environment Setup

Add to your `.bashrc` for persistent setup:

```bash
# ROS 2 Humble
source /opt/ros/humble/setup.bash

# Workspace
source ~/go2_ws/install/setup.bash

# Stair navigation virtual environment
source ~/stair_nav_venv/bin/activate

# DDS configuration (recommended for Unitree)
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=<PeerConfig>
```

### 2.3 Verification

#### 2.3.1 Check Installation

```bash
# Verify all packages are built
ros2 pkg list | grep -E "unitree|nav2|stair"

# Expected output:
# unitree_go2_nav_humble
# unitree_go2_nav_interfaces
# nav2_bringup
# nav2_msgs

# Verify executable availability
ros2 run unitree_go2_nav_humble --help
```

#### 2.3.2 Test Scripts

```bash
# Test stair detection (requires point cloud input)
ros2 run unitree_go2_nav_humble test_stair_detector.sh

# Test RL policy loading
ros2 run unitree_go2_nav_humble test_rl_stair_navigation.py

# Verify mode switching
ros2 run unitree_go2_nav_humble switch_navigation_mode.sh
```

---

## 3. Quick Start

### 3.1 Basic Usage

#### Launch Stair Navigation

```bash
# Launch with Nav2 integration
ros2 launch unitree_go2_nav_humble stair_navigation.launch.py \
  use_sim_time:=false \
  model_path:=~/go2_stair_models/stair_policy_v1.0.pth

# Launch standalone mode (no Nav2)
ros2 launch unitree_go2_nav_humble stair_navigation.launch.py \
  standalone_mode:=true \
  use_sim_time:=false
```

#### Test Stair Detection

```bash
# In a separate terminal, echo stair detection results
ros2 topic echo /stair_detection/status

# Trigger manual detection check
ros2 service call /stair_detection/trigger \
  std_srvs/srv/Trigger {}
```

#### Test RL Policy

```bash
# Run RL policy in dummy mode (no robot motion)
ros2 launch unitree_go2_nav_humble rl_stair_test.launch.py \
  dummy_mode:=true \
  model_path:=~/go2_stair_models/stair_policy_v1.0.pth

# Monitor policy inference
ros2 topic echo /rl_policy/action
```

### 3.2 First-Time Setup Checklist

- [ ] **Install dependencies**: All ROS 2 and Python packages installed
- [ ] **Download model**: Pre-trained stair navigation model downloaded
- [ ] **Build package**: `colcon build` completes without errors
- [ ] **Test in dummy mode**: All components start without robot connection
- [ ] **Test on robot**: System works with actual hardware

---

## 4. Usage Guide

### 4.1 Stair Detection

#### How It Works

The stair detection system uses geometric analysis of point cloud data to identify stair structures:

1. **Point Cloud Acquisition**: Subscribe to `/utlidar/cloud_deskewed`
2. **Ground Plane Segmentation**: Remove floor points using RANSAC
3. **Vertical Structure Detection**: Identify rising edges characteristic of stairs
4. **Stair Step Extraction**: Calculate step height, depth, and count
5. **Confidence Scoring**: Assign confidence to detected stair features

```
Point Cloud → Ground Removal → Edge Detection → Step Fitting → Stair Output
```

#### Topics and Services

| Topic/Service | Type | Description |
|--------------|------|-------------|
| `/stair_detection/cloud` | `sensor_msgs/PointCloud2` | Input point cloud |
| `/stair_detection/stairs` | `StairArray` (custom) | Detected stairs info |
| `/stair_detection/status` | `StairDetectionStatus` | Detection confidence |
| `/stair_detection/trigger` | `std_srvs/Trigger` | Manual detection trigger |
| `/stair_detection/reset` | `std_srvs/Empty` | Reset detection state |

#### Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `min_step_height` | float | 0.10 | Minimum step height (m) |
| `max_step_height` | float | 0.35 | Maximum step height (m) |
| `min_step_depth` | float | 0.15 | Minimum step depth (m) |
| `detection_threshold` | float | 0.75 | Confidence threshold |
| `max_stair_count` | int | 20 | Maximum stairs to detect |
| `point_cloud_timeout` | float | 2.0 | Timeout for PC data (s) |

#### Troubleshooting

**Issue**: No stairs detected
- Check point cloud topic is publishing (`ros2 topic hz /utlidar/cloud_deskewed`)
- Verify lidar is not blocked or dirty
- Increase `detection_threshold` if false positives are low

**Issue**: False positive stair detection
- Decrease `detection_threshold` to 0.6
- Increase `min_step_height` to filter noise

### 4.2 RL Stair Navigation

#### Loading the Model

```python
# Load RL policy in Python node
from stable_baselines3 import PPO

model_path = "/path/to/stair_policy_v1.0.pth"
model = PPO.load(model_path)

# For onnx export
import onnxruntime as ort
session = ort.InferenceSession(f"{model_path}.onnx")
```

#### Observation/Action Spaces

**Observation Space** (Box):
- robot_state: 18 dims (joint positions, velocities)
- lidar_features: 256 dims (compressed point cloud)
- stair_features: 12 dims (height, depth, angle, relative position)
- previous_action: 3 dims (vx, vy, vyaw)

**Action Space** (Box):
- target_velocity: 3 dims (vx, vy, vyaw)
- bounded to max values

#### Safety Features

- **Command Timeout**: Commands older than 0.5s are stopped
- **Velocity Limits**: Max vx=0.5 m/s, max vyaw=1.0 rad/s
- **Fall Detection**: Automatically switch to safety mode on fall detection
- **Emergency Stop**: Topic `/emergency_stop` triggers immediate halt

#### Manual Control

```bash
# Switch to manual override
ros2 topic pub /mode_switch request std_msgs/String "data: 'manual'"

# Send direct velocity commands
ros2 topic pub /manual_cmd geometry_msgs/Twist "{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

### 4.3 Navigation Mode Switching

#### Automatic Mode Switching

The system automatically switches modes based on stair detection:

```
Normal Nav2 → Stair Detected → RL Stair Mode → Stair Cleared → Normal Nav2
```

Conditions for RL stair mode activation:
1. Stair detection confidence > 0.8
2. Robot is within 1.5m of detected stair
3. No emergency stop active

#### Manual Mode Switching

```bash
# Request specific mode
ros2 service call /navigation_mode/set std_srvs/srv/Trigger "{mode: 'rl_stair'}"

# Available modes:
# - "normal": Standard Nav2 navigation
# - "rl_stair": RL-based stair navigation
# - "manual": Direct velocity control
# - "safety": Minimal motion for recovery
```

#### Safety Checks

Before mode transition:
1. Verify all nodes are healthy
2. Check command timeout status
3. Validate point cloud data fresh
4. Confirm no emergency stop requested

#### Status Monitoring

```bash
# Monitor current mode
ros2 topic echo /navigation_mode/status

# Check transition status
ros2 service call /navigation_mode/health_check std_srvs/srv/Trigger {}
```

---

## 5. Integration with Nav2

### 5.1 Standalone Mode

#### Launch File Usage

```bash
# Launch stair navigation without Nav2
ros2 launch unitree_go2_nav_humble stair_navigation.launch.py \
  standalone_mode:=true \
  use_sim_time:=false \
  model_path:=~/go2_stair_models/stair_policy_v1.0.pth
```

#### Parameters

| Parameter | Description | Default |
|-----------|-------------|---------|
| `standalone_mode` | Run without Nav2 | false |
| `use_sim_time` | Use simulation time | false |
| `model_path` | Path to RL model | "" |

#### RViz Visualization

```bash
# Launch RViz for visualization
ros2 launch unitree_go2_nav_humble stair_rviz.launch.py

# Add displays:
# - PointCloud2: /stair_detection/cloud (stairs highlighted)
# - Marker: /stair_detection/markers (stair outlines)
# - Image: /camera/stair_overlay (annotated view)
```

### 5.2 Integrated Mode

#### Integration with Existing Navigation

Modify `nav2_humble_params.yaml` to add stair navigation behavior:

```yaml
behavior_server:
  ros__parameters:
    behavior_plugins: [spin, backup, drive_on_heading, wait, stair_navigate]
    stair_navigate:
      plugin: stair_navigation/StairNavigateBehavior
      enabled: true
      stair_action_duration: 30.0
      stair_timeout: 60.0
```

#### Behavior Tree Modifications

Add stair navigation to your behavior tree XML:

```xml
<!-- Add to your_nav2_behavior_tree.xml -->
<root>
  <BehaviorTree ID="MainTree">
    <SequenceStar name="NavigateWithStairs">
      <!-- Normal navigation -->
      <ComputePathToPose goal="{goal}" path="{path}"/>
      <FollowPath path="{path}"/>

      <!-- Stair handling fallback -->
      <Fallback name="StairRecovery">
        <StairNavigateAction goal="{goal}"/>
        <ComputePathToPose goal="{goal}" path="{path}"/>
      </Fallback>
    </SequenceStar>
  </BehaviorTree>
</root>
```

#### Configuration

```bash
# Full Nav2 + Stair navigation launch
ros2 launch unitree_go2_nav_humble navigation_humble.launch.py \
  database_path:=$HOME/maps/go2_rtabmap.db \
  use_nav2_rviz:=true \
  enable_stair_navigation:=true \
  model_path:=~/go2_stair_models/stair_policy_v1.0.pth
```

---

## 6. Configuration

### 6.1 Stair Detection Parameters

#### Detection Thresholds

```yaml
stair_detector:
  ros__parameters:
    # Step geometry
    min_step_height: 0.10        # meters
    max_step_height: 0.35        # meters
    min_step_depth: 0.15         # meters
    max_step_depth: 0.50         # meters

    # Detection sensitivity
    detection_threshold: 0.75    # 0.0 to 1.0
    edge_threshold: 0.65        # edge detection confidence

    # Filtering
    min_point_count: 50          # minimum points per stair
    max_stair_count: 20          # maximum stairs detected
    ransac_threshold: 0.05      # ground plane RANSAC tolerance

    # Timeouts
    point_cloud_timeout: 2.0     # seconds
    detection_rate: 10.0        # Hz
```

#### Tuning Guidelines

| Scenario | Parameter | Adjustment |
|----------|-----------|------------|
| Missed stairs | `detection_threshold` | Decrease to 0.6 |
| False positives | `min_step_height` | Increase to 0.15 |
| Slow detection | `detection_rate` | Increase to 15.0 |
| Noise in PC data | `ransac_threshold` | Decrease to 0.03 |

#### Example Configurations

**Indoor Residential (standard stairs)**
```yaml
min_step_height: 0.16
max_step_height: 0.20
min_step_depth: 0.25
detection_threshold: 0.70
```

**Outdoor/Industrial (irregular stairs)**
```yaml
min_step_height: 0.10
max_step_height: 0.40
min_step_depth: 0.15
detection_threshold: 0.60
```

### 6.2 RL Policy Parameters

#### Model Settings

```yaml
rl_policy:
  ros__parameters:
    model_path: "~/go2_stair_models/stair_policy_v1.0.pth"
    observation_window: 0.1      # seconds
    action_delay: 0.02           # control period seconds
    inference_device: "cpu"       # cpu or cuda
```

#### Control Parameters

```yaml
rl_policy:
  ros__parameters:
    # Velocity limits (m/s, rad/s)
    max_vx: 0.5
    max_vy: 0.2
    max_vyaw: 1.0

    # RL-specific
    policy_update_rate: 50.0    # Hz
    observation_stack_size: 4    # number of frames to stack
```

#### Stiffness Tuning

```yaml
stair_controller:
  ros__parameters:
    # Joint stiffness (Nm/rad)
    joint_stiffness: 80.0
    orientation_stiffness: 40.0

    # Impedance control
    damping_ratio: 0.7
    control_bandwidth: 10.0     # Hz
```

#### Safety Limits

```yaml
safety_limits:
  ros__parameters:
    max_velocity: [0.6, 0.3, 1.2]   # [vx, vy, vyaw]
    max_acceleration: [1.0, 0.5, 2.0]
    max_tilt_angle: 45.0             # degrees
    min_battery_level: 20.0          # percentage
    command_timeout: 0.5              # seconds
```

### 6.3 Mode Manager Parameters

#### Transition Settings

```yaml
mode_manager:
  ros__parameters:
    # Mode transition
    transition_timeout: 5.0        # seconds
    transition_confidence: 0.9     # required confidence

    # Safety
    enable_emergency_stop: true
    safety_mode_timeout: 2.0       # seconds

    # Health monitoring
    node_health_timeout: 3.0       # seconds
    check_heartbeat_rate: 1.0     # Hz
```

---

## 7. Testing

### 7.1 Unit Testing

#### Test Stair Detection

```bash
# Create test point cloud data
ros2 run unitree_go2_nav_humble generate_test_cloud.py

# Run detection unit test
ros2 launch unitree_go2_nav_humble test_stair_detector.launch.py

# Expected output: Pass detection tests on synthetic stair data
```

#### Test RL Policy Loading

```python
# test_rl_stair_navigation.py
import unittest
from stair_navigation_rl.policy_loader import PolicyLoader

class TestPolicyLoader(unittest.TestCase):
    def test_model_loading(self):
        loader = PolicyLoader()
        model = loader.load("~/go2_stair_models/stair_policy_v1.0.pth")
        self.assertIsNotNone(model)

    def test_inference(self):
        # Generate mock observation
        obs = np.random.randn(289)  # observation dim
        action = model.predict(obs)
        self.assertEqual(action.shape, (3,))
```

#### Test Mode Switching

```bash
# Test mode transition logic
ros2 run unitree_go2_nav_humble test_mode_switch.py --ros-args -p mode:=rl_stair

# Verify state machine transitions correctly
```

### 7.2 Integration Testing

#### Full System Test

```bash
# Launch complete system in dummy mode
ros2 launch unitree_go2_nav_humble integration_test.launch.py \
  dummy_mode:=true \
  use_sim_time:=true

# Run test suite
pytest /home/boco/myProject/go2-edu/unitree_go2_nav_humble/tests/
```

#### Simulated Stair Test

```bash
# Use Gazebo simulation with stair environment
ros2 launch unitree_go2_nav_humble stair_sim_test.launch.py \
  world:=stairs_standard \
  robot_name:=go2_001

# Monitor performance metrics
ros2 topic echo /stair_test/metrics
```

#### Real Stair Test

```bash
# Verify robot hardware connection
ros2 topic echo /utlidar/robot_odom

# Run real stair test
ros2 launch unitree_go2_nav_humble real_stair_test.launch.py

# Collect test data
ros2 bag record -o stair_test_data /stair_detection/stairs /navigation_mode/status
```

### 7.3 Test Scripts

#### test_stair_detector.sh

```bash
#!/bin/bash
# Test script for stair detection module

echo "=== Testing Stair Detection ==="

# Check if topics are available
echo "Checking topics..."
ros2 topic list | grep -q "stair_detection" && echo "[PASS] Topics available" || echo "[FAIL] Topics missing"

# Test detection trigger
echo "Testing detection trigger..."
ros2 service call /stair_detection/trigger std_srvs/srv/Trigger {}

# Verify output
ros2 topic echo /stair_detection/status --timeout 5
echo "=== Stair Detection Test Complete ==="
```

#### test_rl_stair_navigation.py

```python
#!/usr/bin/env python3
"""Test RL stair navigation module"""

import rclpy
from stair_navigation_rl.rl_node import RLStairNode

def main():
    rclpy.init()
    node = RLStairNode()

    # Test model loading
    if node.load_policy():
        print("[PASS] Policy loaded successfully")
    else:
        print("[FAIL] Policy loading failed")
        return

    # Test observation processing
    test_obs = node.get_observation()
    if test_obs is not None:
        print(f"[PASS] Observation shape: {test_obs.shape}")
    else:
        print("[FAIL] Observation generation failed")

    # Test action generation
    action = node.get_action(test_obs)
    if action is not None:
        print(f"[PASS] Action generated: {action}")
    else:
        print("[FAIL] Action generation failed")

    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

#### switch_navigation_mode.sh

```bash
#!/bin/bash
# Switch navigation mode script

MODE=${1:-"normal"}

echo "Switching to mode: $MODE"
ros2 service call /navigation_mode/set std_srvs/srv/Trigger "{mode: '$MODE'}"

# Verify mode change
sleep 1
ros2 topic echo /navigation_mode/status | grep -A2 "current_mode"
```

---

## 8. Troubleshooting

### 8.1 Common Issues

#### Issue: Model Not Loading

**Symptoms**: RL policy fails to initialize, error in console output

**Diagnosis**:
```bash
# Check model file exists
ls -la ~/go2_stair_models/stair_policy_v1.0.pth

# Verify file integrity
file ~/go2_stair_models/stair_policy_v1.0.pth
sha256sum ~/go2_stair_models/stair_policy_v1.0.pth
```

**Solution**:
1. Ensure model file is downloaded completely
2. Check model format matches expected (.pth or .onnx)
3. Verify disk space is sufficient
4. Re-download model if corrupted

#### Issue: Stair Not Detected

**Symptoms**: `/stair_detection/stairs` remains empty

**Diagnosis**:
```bash
# Check point cloud data
ros2 topic hz /utlidar/cloud_deskewed

# Check detection parameters
ros2 param get /stair_detector detection_threshold

# View raw detection output
ros2 topic echo /stair_detection/detailed
```

**Solution**:
1. Increase detection threshold to 0.60
2. Adjust `min_step_height` for your stair type
3. Check lidar is properly calibrated
4. Ensure stairs are within sensor range (0.5-5m)

#### Issue: Mode Switch Failed

**Symptoms**: Mode change requested but not executed

**Diagnosis**:
```bash
# Check mode manager status
ros2 topic echo /navigation_mode/status

# Check for errors
ros2 node list | grep mode_manager
ros2 doctor
```

**Solution**:
1. Verify all nodes are running (`ros2 node list`)
2. Check safety conditions are met
3. Reset mode manager (`ros2 service call /navigation_mode/reset std_srvs/Empty`)
4. Restart the system if persistent

#### Issue: Communication Errors

**Symptoms**: ROS 2 topics not communicating, timeout errors

**Diagnosis**:
```bash
# Check DDS configuration
ros2 doctor

# Test connectivity
ros2 topic list

# Check CycloneDDS peers
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run rmw_cyclonedds_cpp diagnostic
```

**Solution**:
1. Set proper DDS configuration in `.bashrc`
2. Ensure network connectivity to robot
3. Check firewall settings for DDS ports
4. Verify ROS_DOMAIN_ID is consistent

### 8.2 Debug Tools

#### ROS 2 Topic Monitoring

```bash
# Monitor all stair-related topics
ros2 topic mon /stair_detection/* /navigation_mode/* /rl_policy/*

# Record data for analysis
ros2 bag record -a -o stair_debug

# Echo with timing information
ros2 topic echo /stair_detection/status --rate 10
```

#### Log Inspection

```bash
# View node logs
ros2 run rclcpp_components debug

# Check log files
tail -f ~/.ros/log/latest/*.log

# Set debug verbosity
ros2 run rclcpp_components component_container --ros-args --log-level debug
```

#### DDS Debugging

```bash
# Enable DDS tracing
export CYCLONEDDS_TRACE=7
export CYCLONEDDS_TRACEFILE=/tmp/cyclonedds.log

# Run with DDS diagnostics
ros2 launch unitree_go2_nav_humble debug.launch.py
```

### 8.3 Error Codes and Solutions

| Error Code | Message | Solution |
|------------|---------|----------|
| `E001` | Model file not found | Verify path and download model |
| `E002` | Policy inference failed | Check model compatibility |
| `E003` | Point cloud timeout | Check lidar connection |
| `E004` | Mode transition timeout | Wait or reset system |
| `E005` | Safety limit exceeded | Stop and restart |
| `E006` | Node health check failed | Restart affected node |

---

## 9. Safety Guidelines

### 9.1 Pre-Operation Checklist

- [ ] Robot hardware inspection completed
- [ ] Lidar and sensors cleaned and functional
- [ ] Battery level above 50%
- [ ] Emergency stop button accessible
- [ ] Test environment clear of obstacles
- [ ] All software components verified
- [ ] Network connectivity stable
- [ ] Safety personnel present

### 9.2 During Operation

**DO**:
- Monitor robot posture continuously
- Keep emergency stop accessible
- Maintain visual contact with robot
- Be ready to intervene
- Monitor battery level

**DO NOT**:
- Exceed 15 stairs continuously
- Navigate in low light without proper lighting
- Operate on damaged stairs
- Leave robot unattended
- Override safety limits without justification

### 9.3 Emergency Procedures

**If robot behaves unexpectedly:**
1. Press emergency stop immediately
2. Wait 3 seconds
3. Release emergency stop
4. Take manual control
5. Move robot to safe position
6. Document incident

**Emergency stop command:**
```bash
# Software emergency stop
ros2 topic pub /emergency_stop std_msgs/Bool "data: true"

# Reset emergency stop
ros2 topic pub /emergency_stop std_msgs/Bool "data: false"
```

### 9.4 Limitations

| Limitation | Value | Notes |
|------------|-------|-------|
| Max stair height | 35 cm | Standard residential stairs |
| Max stair count | 20 | Per continuous flight |
| Max slope | 45° | Beyond this RL policy unreliable |
| Min battery | 20% | Below this return to base |
| Max payload | Standard | No additional load during stair nav |
| Max speed | 0.5 m/s | Slower than standard Nav2 |

---

## 10. API Reference

### 10.1 Topics

#### Stair Detection Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/stair_detection/cloud` | `sensor_msgs/PointCloud2` | Sub | Input point cloud from lidar |
| `/stair_detection/stairs` | `StairArray.msg` | Pub | Detected stair array |
| `/stair_detection/status` | `StairDetectionStatus.msg` | Pub | Detection confidence status |
| `/stair_detection/markers` | `visualization_msgs/MarkerArray` | Pub | Visual markers for RViz |
| `/stair_detection/detailed` | `StairDetectionDetailed.msg` | Pub | Full detection info |

#### Navigation Mode Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/navigation_mode/status` | `NavigationModeStatus.msg` | Pub | Current mode and health |
| `/navigation_mode/transition` | `ModeTransition.msg` | Pub | Mode transition events |
| `/mode_switch` | `std_msgs/String` | Sub | Mode switch command |

#### RL Policy Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/rl_policy/action` | `geometry_msgs/Twist` | Pub | RL policy action output |
| `/rl_policy/observation` | `Observation.msg` | Sub | Input to RL policy |
| `/rl_policy/state` | `PolicyState.msg` | Pub | Policy internal state |
| `/rl_policy/health` | `PolicyHealth.msg` | Pub | Policy health status |

#### Safety Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/emergency_stop` | `std_msgs/Bool` | Sub | Emergency stop command |
| `/safety_status` | `SafetyStatus.msg` | Pub | Safety system status |
| `/command_timeout` | `std_msgs/Duration` | Pub | Command timeout status |

### 10.2 Services

| Service | Type | Description |
|---------|------|-------------|
| `/stair_detection/trigger` | `std_srvs/Trigger` | Trigger manual detection |
| `/stair_detection/reset` | `std_srvs/Empty` | Reset detection state |
| `/navigation_mode/set` | `std_srvs/Trigger` | Set navigation mode |
| `/navigation_mode/health_check` | `std_srvs/Trigger` | Check system health |
| `/rl_policy/load` | `LoadPolicy.srv` | Load RL policy |
| `/rl_policy/reload` | `std_srvs/Trigger` | Reload current policy |

### 10.3 Parameters

#### Stair Detector Parameters

```yaml
stair_detector:
  min_step_height: 0.10        # float, meters
  max_step_height: 0.35        # float, meters
  min_step_depth: 0.15         # float, meters
  max_step_depth: 0.50         # float, meters
  detection_threshold: 0.75    # float, 0.0-1.0
  edge_threshold: 0.65        # float, 0.0-1.0
  min_point_count: 50          # int
  max_stair_count: 20          # int
  ransac_threshold: 0.05      # float, meters
  point_cloud_timeout: 2.0    # float, seconds
  detection_rate: 10.0        # float, Hz
  input_topic: "/utlidar/cloud_deskewed"  # string
```

#### RL Policy Parameters

```yaml
rl_policy:
  model_path: "~/go2_stair_models/stair_policy_v1.0.pth"  # string
  observation_window: 0.1     # float, seconds
  action_delay: 0.02          # float, seconds
  inference_device: "cpu"     # string (cpu/cuda)
  max_vx: 0.5                 # float, m/s
  max_vy: 0.2                 # float, m/s
  max_vyaw: 1.0               # float, rad/s
  policy_update_rate: 50.0    # float, Hz
  observation_stack_size: 4    # int
```

#### Mode Manager Parameters

```yaml
mode_manager:
  transition_timeout: 5.0     # float, seconds
  transition_confidence: 0.9  # float, 0.0-1.0
  enable_emergency_stop: true  # bool
  safety_mode_timeout: 2.0    # float, seconds
  node_health_timeout: 3.0    # float, seconds
  check_heartbeat_rate: 1.0   # float, Hz
```

#### High Level Controller Parameters

```yaml
high_level_ctrl:
  control_period_ms: 20       # int, milliseconds
  command_timeout_s: 0.5       # float, seconds
  stop_epsilon: 0.001         # float
  max_vx: 0.5                 # float, m/s
  max_vy: 0.2                 # float, m/s
  max_vyaw: 1.0               # float, rad/s
  sport_state_topic: "sportmodestate"  # string
  sport_request_topic: "/api/sport/request"  # string
  nav_twist_topic: "nav_twist"  # string
```

---

## 11. Examples

### 11.1 Example 1: Navigate Up Stairs

```bash
#!/bin/bash
# Navigate up a standard staircase

# 1. Launch the complete system
ros2 launch unitree_go2_nav_humble stair_navigation.launch.py \
  use_sim_time:=false \
  model_path:=~/go2_stair_models/stair_policy_v1.0.pth

# 2. Wait for system initialization
sleep 5

# 3. Set goal near stair base
ros2 topic pub /goal_pose geometry_msgs/PoseStamped "{\
  header: {stamp: {sec: 0}, frame_id: 'map'}, \
  pose: {position: {x: 2.5, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"

# 4. Monitor navigation
ros2 topic echo /navigation_mode/status

# 5. When stair detected, system auto-switches to RL mode
# Monitor detection:
ros2 topic echo /stair_detection/status
```

### 11.2 Example 2: Manual Mode Switching

```python
#!/usr/bin/env python3
"""Manual mode switching example"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class ManualModeSwitch(Node):
    def __init__(self):
        super().__init__('manual_mode_switch')
        self.pub = self.create_publisher(String, '/mode_switch', 10)

    def switch_to_mode(self, mode):
        msg = String()
        msg.data = mode
        self.pub.publish(msg)
        self.get_logger().info(f'Switched to mode: {mode}')

def main():
    rclpy.init()
    node = ManualModeSwitch()

    # Switch to manual control
    node.switch_to_mode('manual')

    # Give direct commands
    # ... velocity commands ...

    # Switch back to RL stair navigation
    node.switch_to_mode('rl_stair')

    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### 11.3 Example 3: Custom Stair Detection

```python
#!/usr/bin/env python3
"""Custom stair detection with different parameters"""

from stair_detector import StairDetector

# Create detector with custom parameters
detector = StairDetector(
    min_step_height=0.12,    # Taller minimum for outdoor stairs
    max_step_height=0.45,    # Allow taller steps
    detection_threshold=0.60, # Lower threshold for more detection
    max_stair_count=15        # Limit to 15 stairs
)

# Process point cloud
cloud = sensor_msgs.PointCloud2()  # from subscription
stairs = detector.detect(cloud)

# Custom processing
for stair in stairs.stairs:
    if stair.confidence > 0.7:
        print(f"High confidence stair at {stair.position}")
```

---

## 12. Performance Tuning

### 12.1 Detection Optimization

**Real-time Performance Tips**:

1. **Reduce point cloud density**:
   ```yaml
   detector:
     point_cloud_downsample: 0.02  # meters
     max_points: 10000             # limit processing
   ```

2. **Adjust detection rate**:
   ```yaml
   detector:
     detection_rate: 10.0  # balance speed/accuracy
   ```

3. **Use GPU acceleration** (if available):
   ```yaml
   detector:
     use_gpu: true
     gpu_device_id: 0
   ```

### 12.2 RL Policy Tuning

**Inference Optimization**:

1. **Quantize model**:
   ```bash
   # Convert to ONNX and quantize
   python -m stair_navigation.export_onnx \
     --model ~/go2_stair_models/stair_policy_v1.0.pth \
     --output ~/go2_stair_models/stair_policy_quant.onnx \
     --quantize
   ```

2. **Batch observations**:
   ```yaml
   rl_policy:
     batch_size: 4
     async_inference: true
   ```

3. **CPU optimizations**:
   ```yaml
   rl_policy:
     inference_device: "cpu"
     num_threads: 4
   ```

### 12.3 System Performance

**Monitor System Resources**:

```bash
# CPU and memory usage
ros2 run system_monitor cpu_mem_monitor.py

# Topic bandwidth usage
ros2 topic bw /stair_detection/stairs

# Node timing analysis
ros2 run rclcpp_components component_container --ros-args --log-level info
```

**Optimization Checklist**:
- [ ] Reduce unnecessary topic publishing
- [ ] Optimize message queue sizes
- [ ] Use appropriate QoS settings
- [ ] Disable debug topics in production

---

## 13. FAQ

**Q: Can the robot descend stairs?**
A: Yes, the RL policy supports both ascending and descending. Enable descent mode with parameter `stair_direction: "descend"`.

**Q: What is the maximum number of stairs the robot can climb?**
A: The system supports up to 20 stairs per continuous flight. After 20 stairs, the robot should take a break or navigate to a landing.

**Q: How do I improve stair detection accuracy?**
A: Increase detection rate, lower threshold, and ensure good lidar calibration. For specific stair types, adjust min/max step height parameters.

**Q: Can I use a custom trained RL model?**
A: Yes, as long as the model follows the observation/action space interface defined in Section 4.2.

**Q: What should I do if the RL policy fails?**
A: The system has fallback to standard Nav2 navigation. If the policy repeatedly fails, switch to manual mode and report the issue.

**Q: How do I update the stair detection model?**
A: Use the service `/rl_policy/reload` to reload without restarting the node.

**Q: Can stair navigation run without RTAB-Map?**
A: Yes, in standalone mode with the robot's built-in odometry. However, localization accuracy may be reduced.

---

## 14. References

### Related Papers

1. Unitree Go2 Technical Documentation - Unitree Robotics
2. "Deep Reinforcement Learning for Quadruped Stair Climbing" - (if applicable)
3. Nav2 Documentation - Open Navigation

### External Repositories

- [Unitree Official SDK](https://github.com/unitreerobotics)
- [Nav2 Documentation](https://navigation.ros.org/)
- [RTAB-Map ROS2](https://github.com/introlab/rtabmap_ros)

### Unitree Documentation

- [Unitree Go2 Product Page](https://www.unitree.com/go2)
- [Unitree SDK2 Documentation](https://docs.unitree.com/)
- [Unitree ROS2 Wrapper](https://github.com/unitreerobotics/unitree_ros2)

---

## 15. Changelog

### Version 1.0.0 (2026-05-10)

- Initial release for Humble
- Stair detection from point cloud
- RL-based stair navigation
- Mode switching system
- Nav2 integration support
- Comprehensive safety features

### Known Issues

- Descending stairs in low-light conditions may have reduced accuracy
- Multi-story continuous climbing untested beyond 20 stairs

### TODO

- [ ] GPU-accelerated inference support
- [ ] Vision-based stair detection supplement
- [ ] Multi-floor navigation support
- [ ] Smartphone remote control app

---

## Appendix A: Message Definitions

### StairArray.msg

```msg
Header header
Stair[] stairs
float32 confidence
```

### Stair.msg

```msg
geometry_msgs/Pose position
float32 step_height
float32 step_depth
float32 step_width
int32 step_count
float32 confidence
```

### NavigationModeStatus.msg

```msg
string current_mode
string target_mode
bool is_transitioning
bool safety_active
float32 confidence
```

---

## Appendix B: Quick Reference Card

```
┌─────────────────────────────────────────────────────────────┐
│                  STAIR NAVIGATION COMMANDS                  │
├─────────────────────────────────────────────────────────────┤
│ Launch:                                                    │
│   ros2 launch unitree_go2_nav_humble stair_navigation.launch.py │
│                                                             │
│ Emergency Stop:                                            │
│   ros2 topic pub /emergency_stop std_msgs/Bool "data: true" │
│                                                             │
│ Mode Switch:                                               │
│   ros2 service call /navigation_mode/set std_srvs/Trigger   │
│     "{mode: 'rl_stair'}"                                   │
│                                                             │
│ Monitor Detection:                                         │
│   ros2 topic echo /stair_detection/status                  │
│                                                             │
│ Health Check:                                              │
│   ros2 service call /navigation_mode/health_check           │
│     std_srvs/Trigger {}                                   │
└─────────────────────────────────────────────────────────────┘
```

---

*Document generated for Unitree Go2 ROS 2 Humble integration*
*For support, contact the development team or refer to official Unitree documentation*