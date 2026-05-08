#pragma once

#include <string>
#include <vector>
#include <memory>
#include <functional>
#include <rmf_fleet_msgs/msg/location.hpp>
#include <rmf_fleet_msgs/msg/mode_parameter.hpp>
#include <rmf_fleet_msgs/msg/robot_state.hpp>

namespace unitree_manager {

class RobotInterface {
public:
    virtual ~RobotInterface() = default;

    // Initialize connection to the robot
    virtual void init() = 0;

    // Start executing a path
    virtual void execute_path(const std::vector<rmf_fleet_msgs::msg::Location>& path, const std::string& task_id) = 0;

    // Stop robot motion
    virtual void stop() = 0;

    // Execute a custom action (e.g. "stand_up", "free_walk")
    virtual void execute_action(const std::string& action, const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) = 0;

    // Execute an action and call the callback when finished (for payload/arm sync)
    virtual void execute_action_with_callback(
        const std::string& action, 
        const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params,
        std::function<void(bool, const std::string&)> callback) 
    {
        // Default implementation just calls the normal execute_action and immediately triggers callback
        // This is meant to be overridden by C2Robot
        execute_action(action, params);
        if (callback) {
            callback(true, "Default implementation immediately returned success");
        }
    }

    // Teleop Velocity Control (virtual joystick)
    virtual void move(double vx, double vy, double vyaw) {
        (void)vx; (void)vy; (void)vyaw;
    }

    // Absolute point-and-click Navigation
    virtual void move_to_pos(double x, double y, double yaw) {
        (void)x; (void)y; (void)yaw;
    }

    // Update and populate the RobotState (location, battery, mode, path)
    virtual void populate_state(rmf_fleet_msgs::msg::RobotState& state) = 0;

    // Check if the robot connection is healthy
    virtual bool is_connected() = 0;

    // Get current battery percentage (0.0 to 100.0)
    virtual double get_battery() = 0;

    // Trigger charging sequence
    virtual void charge() = 0;
};

} // namespace unitree_manager
