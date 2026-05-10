# unitree_b2_manager — Code Map

## 1. Responsibility

**Role**: RMF Fleet Adapter / Gateway for Unitree GO2/B2 quadruped robots.

This package bridges external RMF (Robot Middleware Framework) systems and the Unitree robot's native navigation stack. It translates RMF high-level navigation/task commands into either:
- **Native Unitree SDK** (SportClient via DDS) for B2 and Go2 robots
- **Nav2 action clients** for go2_nav2 mode (when running SLAM + Nav2 onboard the robot)
- **Cross-domain ROS2 topics** for C2 robots

---

## 2. Architecture Overview

```
RMF Fleet Adapter (rmf_fleet_adapter)
    │
    ├── /robot_path_requests   ──────► GatewayManager::path_request_callback()
    ├── /robot_mode_requests   ──────► GatewayManager::mode_request_callback()
    ├── /dispenser_requests    ──────► GatewayManager::dispenser_request_callback()
    ├── /ingestor_requests     ──────► GatewayManager::ingestor_request_callback()
    ├── /task_api_requests     ──────► GatewayManager::task_api_callback()
    └── /offline_patrol_plan   ──────► GatewayManager::offline_plan_callback()
                                             │
                                       ┌─────┴─────┐
                                       ▼           ▼
                              RobotInterface   PayloadInterface
                              (polymorphic)   (polymorphic)
                                       │           │
          ┌────────────┬───────────┬───┴───┐   ┌───┴──────┐
          ▼            ▼           ▼       ▼   ▼          ▼
     B2Robot   Go2Robot   Go2Nav2Robot  C2Robot  MockArm  MockCamera
     (DDS/SDK)  (DDS/SDK) (Nav2 actions) (cross-  Payload  Payload
                                     domain)
```

---

## 3. Class Hierarchy

### 3.1 RobotInterface (Abstract Base)

**File**: `include/unitree_b2_manager/robot_interface.hpp`

Defines the contract every robot adapter must implement.

```cpp
class RobotInterface {
    virtual void init() = 0;
    virtual void execute_path(const std::vector<rmf_fleet_msgs::msg::Location>& path,
                               const std::string& task_id) = 0;
    virtual void stop() = 0;
    virtual void execute_action(const std::string& action,
                                 const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) = 0;
    virtual void execute_action_with_callback(
        const std::string& action,
        const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params,
        std::function<void(bool, const std::string&)> callback) = 0;
    virtual void move(double vx, double vy, double vyaw) = 0;   // teleop velocity
    virtual void move_to_pos(double x, double y, double yaw) = 0; // point-and-click
    virtual void populate_state(rmf_fleet_msgs::msg::RobotState& state) = 0;
    virtual bool is_connected() = 0;
    virtual double get_battery() = 0;
    virtual void charge() = 0;
};
```

### 3.2 B2Robot

**File**: `src/b2_robot.cpp`, `include/unitree_b2_manager/b2_robot.hpp`

- Connects to Unitree B2 robot via DDS using `unitree::robot::b2::SportClient`
- Subscribes to `rt/sportmodestate` (position, imu) and `rt/lowstate` (battery BMS SOC)
- **Path execution**: Builds a `vector<PathPoint>` with timestamps, resamples to 0.06s intervals, batches into ≤30-point chunks
- **Batching**: `execute_path_batch()` sends 30-point chunks via `sport_client_->TrajectoryFollow()`, uses `condition_variable` for timing
- **Motion setup**: `FreeWalk() → ContinuousGait(true) → SwitchGait(1) → SpeedLevel(1)` before first path
- **State reporting**: Uses `current_sport_state_.position()[0/1]` for x/y, `imu_state().rpy()[2]` for yaw
- **Battery**: Reads `current_low_state_.bms_state().soc()` directly (0-100%)
- **Actions**: stand_up, lie_down, damp, balance_stand, recovery_stand, free_walk, vision_walk, continuous_gait, switch_gait, speed_level, euler (head/pose), body_height

### 3.3 Go2Robot

**File**: `src/go2_robot.cpp`, `include/unitree_b2_manager/go2_robot.hpp`

- Uses `unitree::robot::go2::SportClient` (different namespace from B2)
- Subscribes to `rt/sportmodestate` and `rt/lowstate`
- **Path execution**: Own P-controller path-following thread (not SDK TrajectoryFollow)
  - Computes heading error, turns then drives forward at 0.5 m/s
  - 0.25m arrival tolerance per waypoint
- **Battery**: Always returns 100.0 (no actual BMS parsing)
- **Actions**: stand_up, lie_down, damp, balance_stand, recovery_stand, sit, rise_sit, hello, stretch, heart, pose_on/off, scrape, front_flip, front_jump, front_pounce, dance1/2, left_flip, back_flip, hand_stand_on/off, free_walk

### 3.4 Go2Nav2Robot

**File**: `src/go2_nav2_robot.cpp`, `include/unitree_b2_manager/go2_nav2_robot.hpp`

- Uses **Nav2 action clients** instead of native Unitree SDK
- Two modes controlled by parameter `go2_nav2_navigation_mode` (`"navigate_to_pose"` or `"follow_path"`):
  - **`navigate_to_pose`** (default): Sends each waypoint sequentially as a separate `nav2_msgs/action/NavigateToPose` goal. On `SUCCEEDED`, advances to next waypoint. On `ABORTED`, stops.
  - **`follow_path`**: Sends the entire path as a single `nav2_msgs/action/FollowPath` goal. Robot navigates autonomously through all poses.
- **Pose source**: TF2 lookup of transform `map → base_link` at 100ms intervals
- **Battery source**: Subscribes to `/lowstate` (unitree_go::msg::LowState), reads `bms_state.soc` (0-100%), also captures `power_v`, `power_a`, `bms_status`, `bms_current`
- **Path chunking**: If path > 30 points, truncated to 30 (Nav2 handles replanning for remaining)
- **Stop**: Cancels active goal via `async_cancel_all_goals()`
- **Charge**: No-op in Nav2 mode; caller (GatewayManager) handles charger navigation

### 3.5 C2Robot

**File**: `src/c2_robot.cpp`, `include/unitree_b2_manager/c2_robot.hpp`

- Cross-domain communication (uses a separate ROS context/node for robot comms)
- **Navigation**: Uses `nav2_msgs/action/FollowPath` action client (robot sends cmd_vel physically)
- **Pose**: Subscribes to `/amcl_pose` (geometry_msgs/PoseWithCovarianceStamped)
- **Battery**: Subscribes to `PowerVoltage` (std_msgs/Float32), maps to SoC% via [v_min=10.0, v_max=12.6]
- **Actions**: execute_action_with_callback for async payload (pick_red/place_red) completion
- **Dispenser/Ingestor**: Pick/place handled via service clients with mutex-locked concurrency flags

---

## 4. GatewayManager (Main Node)

**File**: `src/gateway_manager.cpp`, `include/unitree_b2_manager/gateway_manager.hpp`

### 4.1 RMF Topic Subscriptions (Input)

| Topic | Callback | Purpose |
|-------|----------|---------|
| `/{adapter_ns}/robot_path_requests` | `path_request_callback` | Primary RMF path requests |
| `/robot_path_requests` | `path_request_callback` | Root namespace fallback |
| `/{robot_name}/robot_path_requests` | `path_request_callback` | Robot-specific fallback |
| `/{adapter_ns}/robot_mode_requests` | `mode_request_callback` | Primary RMF mode/action requests |
| `/robot_mode_requests` | `mode_request_callback` | Root namespace fallback |
| `/{robot_name}/robot_mode_requests` | `mode_request_callback` | Robot-specific fallback |
| `dispenser_requests` | `dispenser_request_callback` | RMF DispenserRequest |
| `ingestor_requests` | `ingestor_request_callback` | RMF IngestorRequest |
| `task_api_requests` | `task_api_callback` | RMF Task API (dispatch/patrol_control) |
| `/offline_patrol_plan` | `offline_plan_callback` | JSON offline patrol sequence |
| `set_level_name` | `level_set_callback` | Hot-update current map level |

All subscriptions are registered with QoS 10. The 3x subscription pattern per topic (namespaced, root, robot-specific) ensures compatibility with various RMF fleet adapter configurations.

### 4.2 RMF Topic Publications (Output)

| Topic | Type | Purpose |
|-------|------|---------|
| `fleet_states` | `rmf_fleet_msgs/msg/FleetState` | Robot state to RMF |
| `workcell_states` | `rmf_workcell_msgs/msg/WorkcellState` | Workcell status |
| `dispenser_states` | `rmf_dispenser_msgs/msg/DispenserState` | Dispenser status |
| `dispenser_results` | `rmf_dispenser_msgs/msg/DispenserResult` | Dispenser response |
| `ingestor_states` | `rmf_ingestor_msgs/msg/IngestorState` | Ingestor status |
| `ingestor_results` | `rmf_ingestor_msgs/msg/IngestorResult` | Ingestor response |
| `/action_execution_notice` | `rmf_fleet_msgs/msg/ModeRequest` | Mode ACK/NOTICE |
| `/robot_path_requests` | `rmf_fleet_msgs/msg/PathRequest` | Internal path forwarding |
| `task_api_requests` | `rmf_task_msgs/msg/ApiRequest` | Task cancellation |
| `set_level_name` | `std_msgs/msg/String` | Hot-update level (internal) |

### 4.3 RMF Message Types

**PathRequest** (`rmf_fleet_msgs/msg/PathRequest`):
```cpp
string robot_name
string fleet_name
string task_id
rmf_fleet_msgs/Location[] path  // vector of waypoints
```

**ModeRequest** (`rmf_fleet_msgs/msg/ModeRequest`):
```cpp
string robot_name
string fleet_name
uint8 mode           // MODE_IDLE=0, MODE_MOVING=1, MODE_PAUSED=2,
                     // MODE_CHARGING=3, MODE_DOCKING=4, MODE_PERFORMING_ACTION=5
string task_id
rmf_fleet_msgs/ModeParameter[] parameters  // [{name="action", value="..."}]
```

**FleetState** (`rmf_fleet_msgs/msg/FleetState`):
```cpp
string name
rmf_fleet_msgs/RobotState[] robots
```

**RobotState** (`rmf_fleet_msgs/msg/RobotState`):
```cpp
string name
string task_id
double battery_percent
rmf_fleet_msgs/Location location  // x, y, yaw, level_name, t
rmf_fleet_msgs/RobotMode mode    // mode enum
rmf_fleet_msgs/Location[] path   // remaining path
```

**DispenserRequest** (`rmf_dispenser_msgs/msg/DispenserRequest`):
```cpp
string request_guid
string target_guid    // e.g. "pickup", "pick_red"
DispenserItem[] items // [{type_guid, quantity}]
```

**IngestorRequest** (`rmf_ingestor_msgs/msg/IngestorRequest`):
```cpp
string request_guid
string target_guid    // e.g. "place", "place_red"
IngestorItem[] items
```

### 4.4 Robot Model Selection

At startup, `init_robot()` checks the `robot_model` parameter:

| robot_model | RobotInterface instantiated |
|-------------|------------------------------|
| `"b2"` (default) | `B2Robot` |
| `"go2"` | `Go2Robot` |
| `"go2_nav2"` | `Go2Nav2Robot` |
| `"c2"` | `C2Robot` |

### 4.5 Coordinate Transformation

RMF uses its own map coordinate frame. The adapter transforms to robot coordinates using parameters:
- `map_scale` (default 1.0)
- `map_translation_x`, `map_translation_y` (default 0.0)
- `map_rotation` (default 0.0 rad)

Formula (mirrors fleet_adapter's `_transform`):
```
robot_x = map_scale * (rmf_x * cos(rot) - rmf_y * sin(rot)) + trans_x
robot_y = map_scale * (rmf_x * sin(rot) + rmf_y * cos(rot)) + trans_y
```

This transformation is applied in:
- `transform_rmf_to_robot()` — direct coordinate transform
- `load_nav_graph()` — vertex coordinates are transformed as they're loaded
- `find_path_to_node()` / `find_path_to_charger()` — BFS works in robot frame
- `advance_offline_patrol()` — fallback direct path uses transformed coordinates

### 4.6 Offline Patrol State Machine

Triggered by JSON on `/offline_patrol_plan`:
```json
{
  "robot_name": "b2_robot",
  "task_id": "patrol_001",
  "rounds_total": 3,
  "sequence": [
    {
      "waypoint_name": "wp1",
      "x": 5.0, "y": 3.0, "yaw": 0.0,
      "map_name": "L1",
      "actions": [{"type": "wait", "duration": 5.0}]
    }
  ]
}
```

State machine (`PatrolState` enum):
```
IDLE → NAVIGATING → (arrival check) → PERFORMING_ACTION / WAITING
       ↑                                      │
       └────────────── action/wait done ←────┘
```

- **NAVIGATING**: Monitors `state.mode == MODE_IDLE && state.path.empty()` as arrival signal. If robot stops but is >0.5m from target, retries path send (handles Nav2 failures or path truncation to 30 points).
- **WAITING**: Timer-based wait for `action.duration` seconds.
- **PERFORMING_ACTION**: Delegates to `PayloadInterface` or `robot_->execute_action_with_callback()`.
- **CHARGING_INTERRUPT**: Triggered when battery < threshold during patrol. Finds charger path via BFS, navigates, calls `charge()`, waits for 95% SoC, resumes previous state.
- **PAUSED**: Triggered by `patrol_control` API command (pause/resume). Respects remaining wait duration.

### 4.7 Offline Charging

When `g_is_online == false` and battery < `offline_battery_threshold` (default 20%):
1. Find path to charger using BFS on loaded nav graph (`find_path_to_charger()`)
2. Execute path via `robot_->execute_path(charge_path, "offline_charge_task")`
3. When robot arrives (mode=IDLE, path empty), call `robot_->charge()`
4. When battery > 95%, clear charging flag and resume normal operations

### 4.8 Navigation Graph

Loaded from YAML via `load_nav_graph(yaml_path)`:
```yaml
levels:
  L1:
    vertices:
      - [10.5, 22.0, {name: charger_1, is_charger: true}]
      - [15.0, 25.0, {name: wp1}]
    lanes:
      - [0, 1]  # bidirectional edges
```

- BFS from current position to target/charger
- Returns vector of `rmf_fleet_msgs::Location` in robot coordinates (already transformed during load)
- Charger vertex marked with `is_charger: true`; index stored in `charger_vertex_index_`

---

## 5. Payload System

**File**: `include/unitree_b2_manager/payload_interface.hpp`, `include/unitree_b2_manager/mock_payloads.hpp`

### 5.1 PayloadInterface (Abstract)

```cpp
class PayloadInterface {
    virtual std::string get_guid() const = 0;
    virtual void init(std::shared_ptr<rclcpp::Node> node) = 0;
    virtual bool is_connected() const = 0;
    virtual void execute_action(const std::string& action,
                                  const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) = 0;
    virtual rmf_workcell_msgs::msg::WorkcellState get_workcell_state() = 0;
    virtual rmf_dispenser_msgs::msg::DispenserState get_dispenser_state() = 0;
    virtual rmf_ingestor_msgs::msg::IngestorState get_ingestor_state() = 0;
    virtual bool is_workcell() const = 0;
    virtual bool is_dispenser() const = 0;
    virtual bool is_ingestor() const = 0;
    virtual void update() = 0;
};
```

### 5.2 MockArmPayload

Simulates an arm used for pick/place operations. Each instance is either a dispenser or ingestor (not both).

- **GUIDs registered**: `"pick_red"` (dispenser), `"place_red"` (ingestor), `"pickup"` (dispenser), `"place"` (ingestor)
- **States**: IDLE ↔ BUSY (transitions via `execute_action()` and `set_idle()`)
- **execute_action("dispense"/"grab")**: Sets BUSY, stores `request_guid` in queue
- **execute_action("ingest"/"release")**: Sets BUSY, stores `request_guid` in queue
- **Anti-reentrancy**: 20-second debounce on identical `request_guid`; also checks BUSY state before accepting new request

### 5.3 MockCameraPayload

Simulates a camera capture workcell.

- **GUID**: `{robot_name}_camera`
- **Action**: `"capture_image"` → BUSY for one update cycle → IDLE

---

## 6. Data Flow: RMF Request → Robot Action

### 6.1 PathRequest Flow

```
RMF fleet_adapter
    ↓ (PathRequest: robot_name, fleet_name, task_id, path[])
    ↓
GatewayManager::path_request_callback()
    ↓ filter by robot_name/fleet_name
    ↓ check g_is_online (reject if offline)
    ↓ check is_offline_patrolling_ (ignore unless preempted)
    ↓ transform_rmf_to_robot() on each waypoint (if needed)
    ↓
robot_->execute_path(transformed_path, task_id)
    ↓
[Go2Nav2Robot]: send NavigateToPose goal (sequential waypoints)
                 OR send FollowPath goal (whole path)
[Go2Robot]:     start path_following_thread(), P-controller drives to waypoints
[B2Robot]:      build PathPoint vector, batch to 30pts, TrajectoryFollow
[C2Robot]:      send FollowPath action goal
    ↓ (result callback on goal completion)
    ↓
robot_->populate_state(state) → state.mode = MODE_MOVING / MODE_IDLE
    ↓
GatewayManager::publish_fleet_state() → FleetState.msg → /fleet_states
```

### 6.2 ModeRequest Flow (Actions)

```
RMF fleet_adapter
    ↓ (ModeRequest: robot_name, fleet_name, mode=MODE_DOCKING, parameters=[action])
    ↓
GatewayManager::mode_request_callback()
    ↓ filter by robot_name/fleet_name
    ↓ handle "emergency_return" → abort patrol, navigate to charger
    ↓ handle "patrol_control"/"pause"/"resume" → ACK immediately
    ↓ handle JSON embedded in action → start offline patrol
    ↓ check g_is_online / is_offline_patrolling_
    ↓
    if mode == MODE_CHARGING:
        robot_->charge()
    else if mode == MODE_DOCKING:
        if action starts with "arm_" → payloads_[0]->execute_action(...)
        if action starts with "camera_" → payloads_[1]->execute_action(...)
        else → robot_->execute_action(action, params)
    else if mode == MODE_PAUSED || MODE_IDLE:
        robot_->stop()
    ↓
publish action_execution_notice (ModeRequest MODE_IDLE) to /action_execution_notice
```

### 6.3 DispenserRequest Flow (Pick)

```
RMF fleet_adapter
    ↓ (DispenserRequest: target_guid="pickup"/"pick_red", request_guid, items)
    ↓
GatewayManager::dispenser_request_callback()
    ↓ anti-reentrancy debounce (20s same request_guid)
    ↓ check arm BUSY state → reject if busy
    ↓
publish DispenserResult ACKNOWLEDGED immediately
    ↓
payload->execute_action("dispense", params, request_guid) → set BUSY
publish_payload_states() → RMF knows arm is busy
    ↓
robot_->execute_action_with_callback("pick_red", params, callback)
    ↓ (async completion)
    ↓
on_pick_red_completed(success, message, request_guid, target_guid)
    ↓
payload->set_idle() → reset to IDLE
publish_payload_states()
    ↓
publish DispenserResult SUCCESS / FAILED to /dispenser_results
```

### 6.4 Battery Monitoring Flow

```
[/lowstate] topic (unitree_go::msg::LowState)
    │
    ├── Go2Nav2Robot: subscribes directly in init()
    │   └── callback extracts: bms_state.soc, power_v, power_a, bms_status, bms_current
    │       └── stored in atomic variables: battery_percent_, power_v_, power_a_, etc.
    │
    ├── B2Robot: LowStateHandler stores current_low_state_
    │   └── get_battery() → current_low_state_.bms_state().soc()
    │
    └── Go2Robot: LowStateHandler stores current_low_state_
        └── get_battery() → always 100.0 (no actual BMS parsing)

GatewayManager::timer_callback() (100ms loop):
    ├── robot_->get_battery() → for offline charging threshold check
    └── robot_->populate_state(state) → state.battery_percent = get_battery()
            ↓
    publish_fleet_state() → FleetState.robots[].battery_percent
```

---

## 7. Key Parameters

| Parameter | Type | Default | Purpose |
|-----------|------|---------|---------|
| `robot_model` | string | `"b2"` | Which robot adapter to load |
| `robot_name` | string | `"b2_robot"` | Robot identifier in RMF |
| `fleet_name` | string | `"test_robot"` | Fleet name in RMF |
| `network_interface` | string | `""` | DDS network interface |
| `domain_id` | int | `6` | DDS domain for robot communication |
| `robot_domain_id` | int | `99` | DDS domain for C2 cross-domain comms |
| `dds_config_file` | string | `""` | CycloneDDS config file path |
| `adapter_ns` | string | `"fleet_adapter"` | Namespace for RMF topics |
| `level_name` | string | `"L1"` | Current map level |
| `nav_graph_path` | string | `""` | Path to YAML nav graph |
| `map_scale` | double | `1.0` | RMF→Robot coordinate scale |
| `map_translation_x/y` | double | `0.0` | RMF→Robot coordinate offset |
| `map_rotation` | double | `0.0` | RMF→Robot coordinate rotation |
| `offline_battery_threshold` | double | `20.0` | Battery % triggering offline charge |
| `go2_nav2_navigation_mode` | string | `"navigate_to_pose"` | Nav2 mode for Go2Nav2Robot |

---

## 8. UnitreeRobotManager (Python Supervisor)

**File**: `scripts/unitree_robot_manager.py`

A ROS2 Python node that acts as a **process supervisor**, not a direct fleet adapter.

### Responsibilities:
1. **Spawns** `unitree_b2_manager` C++ processes via `subprocess.Popen`
2. **Persists** robot registry to `~/.rmf/unitree_b2_manager/robots.json`
3. **MQTT** listener on `local/{sn}/config` for Admin-configured runtime changes
4. **Hot-updates** `level_name` by publishing to `set_level_name` topic (which GatewayManager subscribes to)
5. **Fleet state monitoring**: Subscribes to `fleet_states`, triggers callbacks when robot arrives at target position

### MQTT Config Message Processing:
```json
{
  "reqId": "123",
  "sn": "unitree_001",
  "robot_name": "b2_robot",
  "startup": {
    "robot_domain_id": 6,
    "network_interface": "eth0",
    "nav_graph_path": "/path/to/graph.yaml",
    "map_translation_x": -32.0,
    "robot_model": "b2"
  },
  "runtime": {"level_name": "L2"}
}
```

On config change: terminate old C++ process, spawn new one with updated parameters.

---

## 9. Launch Configuration

**File**: `unitree_b2_adapter.launch.py`

Launches the Python supervisor node only. The C++ manager processes are spawned dynamically by the Python node based on MQTT config or registry.

```python
Node(
    package='unitree_b2_manager',
    executable='unitree_robot_manager.py',
    name='unitree_robot_manager',
    parameters=[{'sn': LaunchConfiguration('sn')}]
)
```

---

## 10. Dependencies

### ROS 2 Packages
- `rclcpp`, `rclcpp_action`, `rclcpp_components`
- `nav2_msgs` (NavigateToPose, FollowPath actions)
- `nav_msgs` (Path, Odometry)
- `geometry_msgs` (PoseStamped, Twist, PoseWithCovarianceStamped)
- `tf2_ros` (Buffer, TransformListener)
- `rmf_fleet_msgs` (FleetState, PathRequest, ModeRequest, RobotState, Location, RobotMode)
- `rmf_workcell_msgs` (WorkcellState)
- `rmf_dispenser_msgs` (DispenserRequest, DispenserState, DispenserResult)
- `rmf_ingestor_msgs` (IngestorRequest, IngestorState, IngestorResult)
- `rmf_task_msgs` (ApiRequest)
- `std_msgs` (String, Float32)
- `unitree_go` (LowState message type)
- `yaml-cpp`, `nlohmann/json`

### System Dependencies
- CycloneDDS (for Unitree SDK DDS communication)
- MQTT broker (for Python supervisor runtime config)