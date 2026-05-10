# unitree_ros2_example Package Codemap

## Overview

**Package**: `unitree_ros2_example`  
**Location**: `unitree_ros2/example/src/`  
**Type**: ROS2 Ament CMake package  
**Purpose**: Educational examples demonstrating Unitree GO2 robot SDK usage via ROS2

This package contains low-level and high-level control examples for the Unitree GO2 quadruped robot. It serves as a learning reference for understanding the Unitree SDK2 API structure, motor control interfaces, and state feedback systems.

---

## Architecture

```
unitree_ros2_example/
├── src/
│   ├── low_level_ctrl.cpp          # Direct motor PWM control (200Hz)
│   ├── high_level_ctrl.cpp         # Navigation-based velocity control
│   ├── sport_mode_ctrl.cpp         # Trajectory following via Sport API
│   ├── read_low_state.cpp          # Subscribe GO2 motor/IMU/battery states
│   ├── read_low_state_hg.cpp       # Subscribe H1 robot motor states
│   ├── read_motion_state.cpp       # Subscribe sport mode odometry
│   ├── read_wireless_controller.cpp # Subscribe gamepad input
│   ├── record_bag.cpp              # Record state data to rosbag
│   └── common/
│       ├── motor_crc.cpp           # GO2 CRC checksum for LowCmd
│       ├── motor_crc_hg.cpp        # H1 CRC checksum for LowCmd
│       └── ros2_sport_client.cpp   # Sport API request builder
├── include/common/
│   ├── motor_crc.h                 # GO2 motor definitions (12 joints)
│   ├── motor_crc_hg.h              # H1 motor definitions (35 joints)
│   └── ros2_sport_client.h         # Sport API IDs and PathPoint struct
└── CMakeLists.txt
```

---

## Control Hierarchy

```
┌─────────────────────────────────────────────────────────────┐
│                    HIGH-LEVEL CONTROL                        │
│  sport_mode_ctrl.cpp  →  TrajectoryFollow()                 │
│  high_level_ctrl.cpp  →  Move(vx, vy, vyaw)                 │
│  Topics: /api/sport/request  (unitree_api/Request)           │
│           sportmodestate    (unitree_go/SportModeState)      │
└─────────────────────────────────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────┐
│                    SPORT API (1001-1032)                     │
│  Damp, StandUp, StandDown, Move, TrajectoryFollow           │
│  FrontFlip, FrontJump, Dance1, Dance2, etc.                 │
└─────────────────────────────────────────────────────────────┘
                              │
                              ▼
┌─────────────────────────────────────────────────────────────┐
│                    LOW-LEVEL CONTROL                         │
│  low_level_ctrl.cpp  →  Direct motor torque/position cmds   │
│  Topic: /lowcmd (unitree_go/LowCmd) @ 200Hz                 │
│           lowstate  (unitree_go/LowState) @ 500Hz            │
└─────────────────────────────────────────────────────────────┘
```

---

## Key Interfaces

### 1. Sport API (`ros2_sport_client.h`)

The `SportClient` class encapsulates high-level robot commands via the `/api/sport/request` topic.

| API ID | Method | Description |
|--------|--------|-------------|
| 1001 | `Damp()` | Enter damping mode (relax control) |
| 1002 | `BalanceStand()` | Enter balance standing mode |
| 1003 | `StopMove()` | Halt current motion |
| 1004 | `StandUp()` | Rise to standing position |
| 1005 | `StandDown()` | Lower to sitting position |
| 1008 | `Move(vx, vy, vyaw)` | Velocity command (m/s, m/s, rad/s) |
| 1010 | `RiseSit()` | Transition sit→stand |
| 1011 | `SwitchGait(d)` | Change gait pattern |
| 1013 | `BodyHeight(height)` | Adjust body height |
| 1018 | `TrajectoryFollow(path)` | Execute preplanned trajectory |
| 1030 | `FrontFlip()` | Perform front flip |
| 1031 | `FrontJump()` | Execute front jump |
| 1022/1023 | `Dance1()/Dance2()` | Choreographed dance moves |

**PathPoint Structure** (used in trajectory following):
```cpp
typedef struct {
    float timeFromStart;  // seconds from trajectory start
    float x, y, yaw;      // position in initial coordinate frame
    float vx, vy, vyaw;   // velocity commands
} PathPoint;
```

### 2. Motor Control (`motor_crc.h`)

GO2 has 12 joints organized by leg:

| Index | Joint | Location |
|-------|-------|----------|
| FR_0 (0) | Hip | Front Right |
| FR_1 (1) | Thigh | Front Right |
| FR_2 (2) | Calf | Front Right |
| FL_0 (3) | Hip | Front Left |
| FL_1 (4) | Thigh | Front Left |
| FL_2 (5) | Calf | Front Left |
| RR_0 (6) | Hip | Rear Right |
| RR_1 (7) | Thigh | Rear Right |
| RR_2 (8) | Calf | Rear Right |
| RL_0 (9) | Hip | Rear Left |
| RL_1 (10) | Thigh | Rear Left |
| RL_2 (11) | Calf | Rear Left |

**MotorCmd Structure**:
```cpp
typedef struct {
    uint8_t mode;   // 0x01 = torque mode, 0x00 = passive
    float q;         // desired angle (rad)
    float dq;        // desired velocity (rad/s)
    float tau;       // desired torque (N·m)
    float Kp;        // position stiffness (N·m/rad)
    float Kd;        // velocity stiffness (N·m/(rad/s))
} MotorCmd;
```

**Safety Constants**:
- `PosStopF = 2.146E+9` — Position saturation (soft stop)
- `VelStopF = 16000.0` — Velocity saturation (soft stop)

### 3. State Messages

**SportModeState** (`unitree_go/msg/SportModeState`):
- `gait_type`, `foot_raise_height` — Gait parameters
- `position[3]`, `velocity[3]` — Odometry (x, y, z, vx, vy, vz)
- `body_height`, `yaw_speed` — Body state
- `imu_state` — Orientation (rpy[3], quaternion[4])
- `foot_position_body[12]`, `foot_speed_body[12]` — Foot kinematics

**LowState** (`unitree_go/msg/LowState`):
- `imu_state` — Raw IMU (rpy, quaternion, gyroscope, accelerometer)
- `motor_state[12]` — Per-motor (q, dq, ddq, tau_est)
- `foot_force[4]`, `foot_force_est[4]` — Contact sensors
- `power_a`, `power_v` — Battery current/voltage

---

## Example Workflows

### Trajectory Following (`sport_mode_ctrl.cpp`)

```
1. Subscribe to sportmodestate to get initial position (px0, py0, yaw0)
2. Create PathPoint vector (30 points, 0.2s intervals)
3. Fill path with sinusoidal x-trajectory in local frame
4. Transform to global frame using initial heading
5. Call sport_req.TrajectoryFollow(req, path)
6. Publish to /api/sport/request @ 500Hz (dt=0.002s)
```

### Velocity Control (`high_level_ctrl.cpp`)

```
1. Subscribe to nav_twist (unitree_go2_nav_interfaces/NavToPose)
2. Extract x, y, yaw from navigation command
3. Convert to velocity: vx, vy, vyaw
4. Call sport_req.Move(req, vx, vy, vyaw)
5. If cmd_vel near zero → StopMove()
6. Publish to /api/sport/request
```

### Direct Torque Control (`low_level_ctrl.cpp`)

```
1. Initialize LowCmd with all motors in torque mode (0x01)
2. Set all Kp/Kd/q/dq to stop values
3. At 200Hz (5ms timer):
   - Set RL_2 to torque control: q=PosStopF, tau=1.0
   - Set RL_0 to position control: q=0, kp=10, kd=1
   - Calculate CRC checksum via get_crc()
   - Publish to /lowcmd
```

### State Reading (`read_low_state.cpp`)

```
1. Subscribe to lowstate (500Hz) or lf/lowstate (low freq)
2. On callback, extract:
   - IMU: rpy, quaternion, gyroscope, accelerometer
   - Motors: q, dq, ddq, tau_est for all 12 joints
   - Foot forces: raw and estimated contact values
   - Battery: current and voltage
3. Log via RCLCPP_INFO (toggle via #define flags)
```

---

## Topic Summary

| Topic | Type | Direction | Rate | Purpose |
|-------|------|-----------|------|---------|
| `/api/sport/request` | unitree_api/Request | Publish | 500Hz | Sport API commands |
| `/lowcmd` | unitree_go/LowCmd | Publish | 200Hz | Direct motor control |
| `sportmodestate` | unitree_go/SportModeState | Subscribe | 500Hz | High-level odometry |
| `lowstate` | unitree_go/LowState | Subscribe | 500Hz | Motor/IMU states |
| `lf/lowstate` | unitree_go/LowState | Subscribe | Low | Low-freq state |
| `lf/sportmodestate` | unitree_go/SportModeState | Subscribe | Low | Low-freq odometry |
| `/wirelesscontroller` | unitree_go/WirelessController | Subscribe | - | Gamepad input |
| `nav_twist` | unitree_go2_nav_interfaces/NavToPose | Subscribe | - | Navigation goals |

---

## Integration with Navigation

```
┌──────────────────┐     nav_twist      ┌──────────────────┐
│  Navigation      │ ─────────────────► │  high_level_ctrl │ ──► /api/sport/request
│  Stack           │                    │  (converts pose   │      (SportClient API)
│                  │                    │   to velocity)   │
└──────────────────┘                    └──────────────────┘
```

The `high_level_ctrl` node acts as a bridge between the navigation stack and the Sport API:
- Receives `NavToPose` messages with target x, y, yaw
- Converts pose commands to velocity commands
- Sends `Move(vx, vy, vyaw)` or `StopMove()` based on proximity

---

## Dependencies

```xml
<depend>unitree_go</depend>          <!-- GO2 messages and services -->
<depend>unitree_hg</depend>          <!-- H1 robot messages -->
<depend>unitree_api</depend>         <!-- Request/Response API -->
<depend>unitree_go2_nav_interfaces</depend>  <!-- Navigation interfaces -->
<depend>geometry_msgs</depend>       <!-- Twist, Quaternion -->
<depend>rosbag2_cpp</depend>         <!-- Recording support -->
```

---

## Build Targets

| Executable | Source | Purpose |
|------------|--------|---------|
| `low_level_ctrl` | low_level_ctrl.cpp + motor_crc.cpp | Direct motor control |
| `sport_mode_ctrl` | sport_mode_ctrl.cpp + ros2_sport_client.cpp | Trajectory following |
| `high_level_ctrl` | high_level_ctrl.cpp + ros2_sport_client.cpp | Navigation interface |
| `read_low_state` | read_low_state.cpp | Motor/IMU state subscriber |
| `read_low_state_hg` | read_low_state_hg.cpp | H1 state subscriber |
| `read_motion_state` | read_motion_state.cpp | Sport mode state subscriber |
| `read_wireless_controller` | read_wireless_controller.cpp | Gamepad subscriber |
| `record_bag` | record_bag.cpp | Data recording (commented out) |

---

## Educational Value

1. **Sport API Pattern**: Learn how to build JSON-parameterized requests for robot behaviors
2. **Motor Control Fundamentals**: Understand Kp/Kd torque control, soft stops, safety constants
3. **State Estimation**: Extract odometry, IMU, and contact information from robot feedback
4. **CRC Validation**: See how hardware-level checksum protects motor communication
5. **Coordinate Transforms**: Observe local-to-global frame conversion for trajectory commands
6. **ROS2 Timing**: Compare 200Hz direct control vs 500Hz Sport API update rates