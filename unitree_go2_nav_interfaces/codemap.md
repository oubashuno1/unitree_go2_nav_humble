# unitree_go2_nav_interfaces

## Responsibility

Custom message and service definitions for Unitree Go2 robot navigation. This package provides the interface layer that defines how navigation targets and control commands are structured across the GO2 navigation stack.

## Design

### Message Types

#### `NavToPose.msg`

Target pose message for commanding the robot to navigate to a specific position and orientation.

| Field   | Type     | Description                                      |
|---------|----------|--------------------------------------------------|
| `x`     | float64  | Target X coordinate in meters (map frame)        |
| `y`     | float64  | Target Y coordinate in meters (map frame)        |
| `yaw`   | float64  | Target orientation in radians (map frame)        |

**Design Rationale**:
- Uses ENU (East-North-Up) coordinate convention consistent with ROS2 REP-105
- Yaw angle follows standard counterclockwise-positive rotation
- Simple 2D pose representation sufficient for flat-floor indoor navigation
- float64 provides millimeter precision across large navigation areas

### Dependencies

| Package               | Purpose                                      |
|-----------------------|----------------------------------------------|
| `geometry_msgs`       | Declared but not directly used in messages   |
| `std_msgs`            | Declared but not directly used in messages   |
| `rosidl_default_runtime` | Runtime support for message serialization |

## Flow

```
┌─────────────────────┐      NavToPose       ┌──────────────────────┐
│   Navigation        │ ──────────────────▶  │   Motion Controller  │
│   Planner/Goal      │                      │   (go2_controller)   │
│   Publisher         │                      │                      │
└─────────────────────┘                      └──────────────────────┘
```

**Typical Navigation Flow**:

1. **Goal Setting**: Higher-level navigation node publishes `NavToPose` target
2. **Path Planning**: Planner computes path to (x, y, yaw)
3. **Control Execution**: Controller subscribes and executes motion
4. **Feedback**: Odometry/visual里程计 confirms arrival

## Integration

### Publishing Nodes
- Navigation planners (e.g., `go2_navigation`)
- Rviz2 interactive markers
- Mission control interfaces

### Subscribing Nodes
- Motor controller nodes
- Path tracking controllers
- Safety monitoring systems

### Related Packages
- `unitree_go2_controller` - Executes navigation commands
- `unitree_go2_navigation` - Path planning and SLAM
- `unitree_go2_description` - Robot model and TF definitions

## Usage Examples

### Publishing a Navigation Goal (Python)

```python
import rclpy
from rclpy.node import Node
from unitree_go2_nav_interfaces.msg import NavToPose

class NavigationClient(Node):
    def __init__(self):
        super().__init__('nav_client')
        self.publisher = self.create_publisher(NavToPose, '/nav/goal', 10)

    def send_goal(self, x, y, yaw):
        msg = NavToPose()
        msg.x = x
        msg.y = y
        msg.yaw = yaw
        self.publisher.publish(msg)
        self.get_logger().info(f'Sent goal: ({x}, {y}, {yaw})')

# Example: Navigate to (2.5, 1.0) with 45-degree orientation
# client.send_goal(2.5, 1.0, 0.785)  # 0.785 rad ≈ 45°
```

### Subscribing to Navigation Goals (C++)

```cpp
#include <rclcpp/rclcpp.hpp>
#include <unitree_go2_nav_interfaces/msg/nav_to_pose.hpp>

class NavigationServer : public rclcpp::Node {
public:
    NavigationServer() : Node("nav_server") {
        subscription_ = this->create_subscription<NavToPose>(
            "/nav/goal",
            10,
            [this](const NavToPose::SharedPtr msg) {
                RCLCPP_INFO(this->get_logger(),
                    "Received goal: x=%.2f, y=%.2f, yaw=%.2f",
                    msg->x, msg->y, msg->yaw);
                // Execute navigation to target pose
            }
        );
    }

private:
    rclcpp::Subscription<NavToPose>::SharedPtr subscription_;
};
```

### Command Line Interface

```bash
# Publish a goal via topic
ros2 topic pub /nav/goal unitree_go2_nav_interfaces/msg/NavToPose "{x: 1.0, y: 2.0, yaw: 0.5}" --once

# Echo received goals
ros2 topic echo /nav/goal unitree_go2_nav_interfaces/msg/NavToPose
```

## File Structure

```
unitree_go2_nav_interfaces/
├── CMakeLists.txt          # Build configuration for message generation
├── package.xml             # Package metadata and dependencies
├── msg/
│   └── NavToPose.msg       # Target pose message definition
├── srv/                    # (No service definitions currently)
└── codemap.md              # This file
```

## Build Notes

Messages are auto-generated via `rosidl_default_generators` at build time. Generated headers:

| Language | Header Location                                    |
|----------|---------------------------------------------------|
| C++      | `install/include/unitree_go2_nav_interfaces/msg/` |
| Python   | `install/unitree_go2_nav_interfaces/unitree_go2_nav_interfaces/msg/` |
