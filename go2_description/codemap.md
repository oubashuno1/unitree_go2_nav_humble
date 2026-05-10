# go2_description Package Codemap

## 1. Responsibility

**Purpose**: Provides URDF model description, 3D meshes, launch files, and configuration for the Unitree GO2 quadruped robot in ROS2.

**Core Functionality**:
- Defines the complete kinematic and dynamic model of the GO2 robot via URDF/Xacro
- Provides 3D visual meshes (DAE format) for rendering in RViz and simulation
- Supplies Gazebo simulation plugins (IMU, foot contacts, force visualization)
- Delivers launch files for robot visualization, simulation, and state publishing
- Exports joint names and control parameters for downstream control packages

---

## 2. Design

### Package Structure

```
go2_description/
├── CMakeLists.txt          # ament_cmake build configuration
├── package.xml             # ROS2 package metadata
├── launch/
│   ├── load_go2.launch.py          # Primary Python launch (RViz + robot_state_publisher)
│   ├── go2_rviz.launch             # Legacy XML launch for RViz visualization
│   ├── gazebo.launch               # Legacy Gazebo simulation launch
│   ├── simulate_go2.launch.xml      # Full simulation launch (Gazebo + RViz)
│   ├── world_go2.launch.xml        # Gazebo world with ros_gz_bridge
│   └── check_joint.rviz            # RViz configuration for joint checking
├── config/
│   ├── joint_names_go2_description.yaml    # Ordered joint name list for controllers
│   ├── robot_control.yaml                  # Joint-level PID controllers (12 joints)
│   └── go2.rviz                           # RViz display config with RobotModel panel
├── xacro/
│   ├── robot.xacro              # Main robot model (includes all sub-xacros)
│   ├── leg.xacro                # Reusable leg macro (generates 4 legs)
│   ├── const.xacro              # Physical constants, inertial params, joint limits
│   ├── materials.xacro          # Color/material definitions
│   ├── transmission.xacro        # ROS2 control transmissions (EffortJointInterface)
│   └── gazebo.xacro             # Gazebo plugins and physics properties
├── urdf/
│   ├── go2_description.urdf      # Pre-generated flat URDF (from xacro)
│   └── *.png                     # Collision model documentation images
├── meshes/                      # DAE visual meshes (trunk, hip, thigh, calf, foot)
├── dae/                         # Alternative DAE mesh set (base, foot)
└── worlds/                      # Gazebo world files
```

### URDF Architecture

#### Robot Name: `go2`

#### Fixed TF Frame Tree (base_link as root):
```
base_link
├── trunk (fixed joint: floating_base)
│   ├── utlidar_lidar (fixed: lidar_joint)
│   ├── base_footprint (fixed: base_footprint_joint, z offset: -0.213m)
│   ├── imu_link (fixed: imu_joint)
│   ├── front_camera (fixed: front_camera_joint)
│   ├── FL_hip (revolute: FL_hip_joint, axis: x)
│   │   ├── FL_hip_rotor (fixed)
│   │   ├── FL_thigh (revolute: FL_thigh_joint, axis: y)
│   │   │   ├── FL_thigh_rotor (fixed)
│   │   │   ├── FL_calf (revolute: FL_calf_joint, axis: y)
│   │   │   │   ├── FL_calf_rotor (fixed)
│   │   │   │   ├── FL_calfflower (fixed, collision only)
│   │   │   │   ├── FL_calfflower1 (fixed, collision only)
│   │   │   │   └── FL_foot (fixed)
│   │   └── FR_hip (mirror of FL, same structure)
│   ├── RL_hip (rear left, same structure as FL)
│   └── RR_hip (rear right, same structure as FR)
```

#### Joint Names (12 actuated joints):
| Leg | Hip Joint | Thigh Joint | Calf Joint |
|-----|-----------|-------------|------------|
| FL  | FL_hip_joint | FL_thigh_joint | FL_calf_joint |
| FR  | FR_hip_joint | FR_thigh_joint | FR_calf_joint |
| RL  | RL_hip_joint | RL_thigh_joint | RL_calf_joint |
| RR  | RR_hip_joint | RR_thigh_joint | RR_calf_joint |

#### Joint Limits:
| Joint | Lower | Upper | Max Effort | Max Velocity |
|-------|-------|-------|------------|--------------|
| Hip   | ±1.0472 rad (±60°) | 23.7 Nm | 30.1 rad/s |
| Thigh | -1.5708 to 3.4907 rad | 23.7 Nm | 30.1 rad/s |
| Calf  | -2.7227 to -0.8378 rad | 35.55 Nm (RR: 45.43) | 20.06 rad/s |

### Mesh Assets

**Visual Meshes** (in `meshes/` and `dae/`):
- `trunk.dae` - Main body housing
- `hip.dae` / `hip_mirror.dae` - Hip joint segment
- `thigh.dae` / `thigh_mirror.dae` - Upper leg segment
- `calf.dae` / `calf_mirror.dae` - Lower leg segment
- `foot.dae` - Foot end-effector
- `base.dae` - Alternative base mesh

**Mesh Loading**: Uses `package://go2_description/meshes/` URI scheme resolved by robot_state_publisher.

### Xacro Organization

| File | Role |
|------|------|
| `robot.xacro` | Root robot definition; instantiates 4 leg macros with mirror parameters |
| `leg.xacro` | Parametric leg macro generating hip/thigh/calf/foot links and joints |
| `const.xacro` | All physical constants (masses, dimensions, inertias, joint limits) |
| `transmission.xacro` | Defines `hardware_interface/EffortJointInterface` for each joint |
| `gazebo.xacro` | Gazebo plugins (IMU sensor, foot contacts, force/velocity visualization) |
| `materials.xacro` | Shared color definitions |

---

## 3. Flow

### Launch File Flows

#### `load_go2.launch.py` (Primary Visualization)
```
1. Declare launch arguments:
   ├── use_jsp: [gui | jsp | none]  (default: jsp)
   ├── use_rviz: [true | false]      (default: true)
   ├── use_nav2_links: [true | false] (default: false)
   ├── fixed_frame: string            (default: base)
   └── namespace: string              (default: empty)

2. Set launch configurations:
   ├── config_file: go2.rviz
   ├── model: <share>/go2_description/xacro/robot.xacro
   └── rvizconfig: <share>/go2_description/config/go2.rviz

3. Conditional node execution:
   ├── If use_jsp=='jsp': joint_state_publisher node
   ├── If use_jsp=='gui': joint_state_publisher_gui node
   └── If use_rviz=='true': rviz2 node

4. robot_state_publisher node (always):
   ├── Parameter: robot_description = xacro(robot.xacro) with use_nav2_links arg
   └── Parameter: frame_prefix = <namespace>/
```

#### `simulate_go2.launch.xml` (Full Simulation)
```
1. Include load_go2.launch.py (visualization)
2. Include world_go2.launch.xml (Gazebo + bridges)
3. Spawn robot via ros_gz_sim create:
   └── Topic: /robot_description at (0, 0, 0)
```

#### `world_go2.launch.xml` (Gazebo + Bridges)
```
1. Launch gz_sim via ros_gz_sim/launch/gz_sim.launch.py
2. Bridge topics via ros_gz_bridge:
   ├── /model/go2/odometry → /odom (nav_msgs/Odometry)
   ├── /model/go2/tf → /tf (tf2_msgs/TFMessage)
   ├── /model/go2/cmd_vel → /cmd_vel (geometry_msgs/Twist)
   ├── /scan → /scan (sensor_msgs/LaserScan)
   ├── /world/go2_world/model/go2/joint_state → /joint_states
   └── /clock → /clock (rosgraph_msgs/Clock)
```

#### `gazebo.launch` (Legacy Gazebo)
```
1. Include empty_world.launch (Gazebo Classic)
2. static_transform_publisher: base_link → base_footprint (40Hz)
3. spawn_model: load go2_description.urdf into Gazebo
4. rostopic pub /calibrated std_msgs/Bool true
```

### Data Flow (Runtime)

```
Joint State Publisher (GUI or node)
         │
         ▼ (joint_states topic)
robot_state_publisher
         │
         ├──▶ /tf topic ──────────────────▶ RViz / TF display
         │                                      (visualizes robot pose)
         ▼
   robot_description parameter
   (parameter server)
         │
         ▼
    RViz2 node
    (subscribes to /robot_description topic)
    (subscribes to /tf topic)
    (renders 3D robot model)
```

### Simulation Data Flow

```
Gazebo Simulation (gz_sim)
         │
         ▼ (gz bridge)
/model/go2/odometry ──────────▶ /odom ──────────────────▶ Navigation stack
/model/go2/tf ─────────────────▶ /tf ───────────────────▶ TF tree
/model/go2/cmd_vel ────────────▶ /cmd_vel ◀────────────── Motion cmds
/world/.../joint_state ────────▶ /joint_states ◀───────── Controller input
/scan ─────────────────────────▶ /scan ─────────────────▶ SLAM

ros_gz_sim create
         │
         ▼
  /robot_description ──────────▶ Gazebo spawns robot model
```

---

## 4. Integration

### ROS2 Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/robot_description` | `std_msgs/String` | Published by RSP | Full URDF/Xacro as string |
| `/tf` | `tf2_msgs/TFMessage` | Published by RSP | Transform tree for all links |
| `/joint_states` | `sensor_msgs/JointState` | Subscribed by RSP | Current joint positions |
| `/odom` | `nav_msgs/Odometry` | Subscribed (bridge from Gazebo) | Robot odometry |
| `/cmd_vel` | `geometry_msgs/Twist` | Subscribed (bridge from Gazebo) | Velocity commands |
| `/scan` | `sensor_msgs/LaserScan` | Published (bridge from Gazebo) | LIDAR scan data |
| `/trunk_imu` | `sensor_msgs/Imu` | Published (Gazebo plugin) | IMU data |

### Parameters

**robot_state_publisher parameters**:
- `robot_description` (string): Processed URDF/Xacro
- `frame_prefix` (string): Namespace prefix for TF frames

### Dependencies

**Build**: `ament_cmake`

**Runtime**:
- `joint_state_publisher` - Publishes joint states from GUI/slider input
- `joint_state_publisher_gui` - GUI version with visual sliders
- `robot_state_publisher` - Publishes TF tree from URDF + joint states
- `rviz2` - 3D visualization
- `ros_gz_sim` / `gz_sim` - Gazebo simulation (simulation launch)
- `ros_gz_bridge` - Topic bridging between ROS2 and Gazebo

### Downstream Consumers

| Package | Usage |
|---------|-------|
| `go2_controller` / `unitree_legged_control` | Reads `joint_names_go2_description.yaml`, uses `robot_control.yaml` for PID gains |
| Navigation stacks (nav2) | Subscribes to `/odom`, `/tf`, `/scan` from bridged Gazebo topics |
| `go2_ros` | Uses URDF for motion planning and perception |

### File Installation (CMakeLists.txt)

```cmake
install(DIRECTORY launch config meshes xacro urdf worlds
        DESTINATION share/${PROJECT_NAME}/)
```

All directories are installed to `${AMENT_INSTALL_PREFIX}/share/go2_description/` for runtime access via `FindPackageShare`.

---

## 5. Key Implementation Details

### Xacro Processing at Launch
The `robot_state_publisher` node runs `xacro` to convert `robot.xacro` → URDF string at runtime. The `use_nav2_links` argument is passed as a xacro property:
```bash
xacro robot.xacro use_nav2_links:=false
```

### Gazebo Plugin Configuration
- **IMU Sensor**: Attached to `imu_link`, publishes to `trunk_imu`, 1000Hz update rate
- **Foot Contact Plugins**: Unitree custom plugins on each foot for contact detection
- **Force Visualization**: `drawForcePlugin` renders contact forces on feet
- **ros_control**: `gazebo_ros_control` plugin with namespace `/go2_gazebo`

### Collision vs Visual Models
- **Visual**: DAE meshes for realistic rendering
- **Collision**: Simplified primitives (boxes, cylinders, spheres) for physics stability
- Collision models documented in `*.png` files in `urdf/` directory

### Transmission Interface
Each joint uses `hardware_interface/EffortJointInterface` with 1:1 mechanical reduction, enabling torque-based control in Gazebo/ros_control.
