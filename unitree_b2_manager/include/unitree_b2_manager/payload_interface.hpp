#pragma once

#include <string>
#include <vector>
#include <rmf_workcell_msgs/msg/workcell_state.hpp>
#include <rmf_dispenser_msgs/msg/dispenser_state.hpp>
#include <rmf_ingestor_msgs/msg/ingestor_state.hpp>
#include <rmf_fleet_msgs/msg/mode_parameter.hpp>

namespace unitree_manager {

class PayloadInterface {
public:
    virtual ~PayloadInterface() = default;

    // The stable GUID for this payload (e.g., "b2_robot.arm")
    virtual std::string get_guid() const = 0;

    // Initialize the payload
    virtual void init(std::shared_ptr<rclcpp::Node> node) = 0;

    // Check if the payload connection is healthy
    virtual bool is_connected() const = 0;

    // Execute an action on the payload
    virtual void execute_action(const std::string& action, const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) = 0;

    // Return the current states for reporting. A payload could be multiple types.
    virtual rmf_workcell_msgs::msg::WorkcellState get_workcell_state() = 0;
    virtual rmf_dispenser_msgs::msg::DispenserState get_dispenser_state() = 0;
    virtual rmf_ingestor_msgs::msg::IngestorState get_ingestor_state() = 0;

    // Check which roles this payload assumes
    virtual bool is_workcell() const = 0;
    virtual bool is_dispenser() const = 0;
    virtual bool is_ingestor() const = 0;

    // Update internal state
    virtual void update() = 0;
};

} // namespace unitree_manager
