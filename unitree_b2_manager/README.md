# Unitree B2 Manager for RMF

This package provides a ROS 2 interface for the Unitree B2 robot, adapting it to the Open-RMF `full_control` fleet adapter requirements.

## Features

- Connects to Unitree B2 robot using `unitree_sdk2`.
- Publishes robot state to `fleet_states` topic.
- Accepts path requests from `robot_path_requests` and executes them using B2's `TrajectoryFollow` API.
- Accepts mode requests (Pause/Resume/Stop).

## Dependencies

- ROS 2 (Humble/Iron/Rolling)
- `rmf_fleet_msgs`
- `unitree_sdk2` (expected to be in the workspace at `../unitree_sdk2-main`)

## Configuration

Parameters can be set in the launch file or via command line:

- `robot_name`: Name of the robot (default: "b2_robot")
- `fleet_name`: Name of the fleet (default: "b2_fleet")
- `network_interface`: Network interface to connect to robot (default: "eth0" or "enp3s0")
- `level_name`: Initial map level name (default: "L1")

## Usage

1. Build the package:
   ```bash
   colcon build --packages-select unitree_b2_manager
   ```

2. Run the node:
   ```bash
   source install/setup.bash
   ros2 run unitree_b2_manager unitree_b2_manager --ros-args -p network_interface:=eth0
   ```

## Notes on Unitree SDK

This package expects `unitree_sdk2` to be present in the workspace. It links against the static libraries provided in the SDK. Ensure the architecture matches your system (x86_64 or aarch64).
