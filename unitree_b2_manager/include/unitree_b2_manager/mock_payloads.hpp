#pragma once

#include "payload_interface.hpp"
#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/string.hpp>

namespace unitree_manager {

class MockArmPayload : public PayloadInterface {
public:
     MockArmPayload(const std::string& guid, bool is_dispenser) : guid_(guid), is_dispenser_(is_dispenser) {
        workcell_state_.guid = guid_;
        workcell_state_.mode = rmf_workcell_msgs::msg::WorkcellState::IDLE;
        
        if (is_dispenser_) {
            dispenser_state_.guid = guid_;
            dispenser_state_.mode = rmf_dispenser_msgs::msg::DispenserState::IDLE;
        } else {
            ingestor_state_.guid = guid_;
            ingestor_state_.mode = rmf_ingestor_msgs::msg::IngestorState::IDLE;
        }
     }

    std::string get_guid() const override { return guid_; }

    void init(std::shared_ptr<rclcpp::Node> node) override {
        // Here is where the specific payload class subscribes to its specific hardware topics!
        // This could be /arm/joint_states, /arm/status, etc.
        // For demonstration, we create a dummy subscription to a hypothetical hardware topic
        std::string hw_topic = "/hardware/" + guid_ + "/status";
        hw_sub_ = node->create_subscription<std_msgs::msg::String>(
            hw_topic, 10,
            [this](const std_msgs::msg::String::SharedPtr msg) {
                // Parse hardware state and map to RMF states
                if (msg->data == "error") {
                    workcell_state_.mode = rmf_workcell_msgs::msg::WorkcellState::OFFLINE;
                } else if (msg->data == "ready") {
                    workcell_state_.mode = rmf_workcell_msgs::msg::WorkcellState::IDLE;
                }
                hw_connected_ = true;
            });
            
        RCLCPP_INFO(node->get_logger(), "MockArmPayload %s initialized, listening to %s", guid_.c_str(), hw_topic.c_str());
    }

    bool is_connected() const override { return true; /* or return hw_connected_; */ }

    bool is_workcell() const override { return true; }
    bool is_dispenser() const override { return is_dispenser_; }
    bool is_ingestor() const override { return !is_dispenser_; }

    void execute_action(const std::string& action, const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) override {
        execute_action(action, params, "");
    }

    void execute_action(const std::string& action, const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params, const std::string& request_guid) {
        (void)params;
        if (action == "grab" || action == "dispense") {
            workcell_state_.mode = rmf_workcell_msgs::msg::WorkcellState::BUSY;
            dispenser_state_.mode = rmf_dispenser_msgs::msg::DispenserState::BUSY;
            if (!request_guid.empty()) {
                dispenser_state_.request_guid_queue.push_back(request_guid);
            }
        } else if (action == "release" || action == "ingest") {
            workcell_state_.mode = rmf_workcell_msgs::msg::WorkcellState::BUSY;
            ingestor_state_.mode = rmf_ingestor_msgs::msg::IngestorState::BUSY;
            if (!request_guid.empty()) {
                ingestor_state_.request_guid_queue.push_back(request_guid);
            }
        }
    }

    void update() override {
        // Do nothing. The state is now managed asynchronously by the actual robot arm callbacks
        // (on_pick_red_completed / on_place_red_completed) which will call set_idle().
    }

    void set_idle() {
        workcell_state_.mode = rmf_workcell_msgs::msg::WorkcellState::IDLE;
        if (is_dispenser_) {
            dispenser_state_.mode = rmf_dispenser_msgs::msg::DispenserState::IDLE;
            dispenser_state_.request_guid_queue.clear();
        } else {
            ingestor_state_.mode = rmf_ingestor_msgs::msg::IngestorState::IDLE;
            ingestor_state_.request_guid_queue.clear();
        }
    }

    rmf_workcell_msgs::msg::WorkcellState get_workcell_state() override {
        workcell_state_.time = rclcpp::Clock().now();
        return workcell_state_;
    }

    rmf_dispenser_msgs::msg::DispenserState get_dispenser_state() override {
        dispenser_state_.time = rclcpp::Clock().now();
        return dispenser_state_;
    }

    rmf_ingestor_msgs::msg::IngestorState get_ingestor_state() override {
        ingestor_state_.time = rclcpp::Clock().now();
        return ingestor_state_;
    }

private:
    std::string guid_;
    bool is_dispenser_;
    rmf_workcell_msgs::msg::WorkcellState workcell_state_;
    rmf_dispenser_msgs::msg::DispenserState dispenser_state_;
    rmf_ingestor_msgs::msg::IngestorState ingestor_state_;
    
    // Hardware-specific subscriptions
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr hw_sub_;
    bool hw_connected_ = false;
};

class MockCameraPayload : public PayloadInterface {
public:
    MockCameraPayload(const std::string& guid) : guid_(guid) {
        workcell_state_.guid = guid_;
        workcell_state_.mode = rmf_workcell_msgs::msg::WorkcellState::IDLE;
    }

    std::string get_guid() const override { return guid_; }

    void init(std::shared_ptr<rclcpp::Node> node) override {
        (void)node; // For camera, maybe we use a service client instead of a sub
    }

    bool is_connected() const override { return true; }

    bool is_workcell() const override { return true; }
    bool is_dispenser() const override { return false; }
    bool is_ingestor() const override { return false; }

    void execute_action(const std::string& action, const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) override {
        (void)params;
        if (action == "capture_image") {
            workcell_state_.mode = rmf_workcell_msgs::msg::WorkcellState::BUSY;
        }
    }

    void update() override {
        if (workcell_state_.mode == rmf_workcell_msgs::msg::WorkcellState::BUSY) {
            workcell_state_.mode = rmf_workcell_msgs::msg::WorkcellState::IDLE;
        }
    }

    rmf_workcell_msgs::msg::WorkcellState get_workcell_state() override {
        workcell_state_.time = rclcpp::Clock().now();
        return workcell_state_;
    }

    rmf_dispenser_msgs::msg::DispenserState get_dispenser_state() override {
        return rmf_dispenser_msgs::msg::DispenserState(); // Not used
    }

    rmf_ingestor_msgs::msg::IngestorState get_ingestor_state() override {
        return rmf_ingestor_msgs::msg::IngestorState(); // Not used
    }

private:
    std::string guid_;
    rmf_workcell_msgs::msg::WorkcellState workcell_state_;
};

} // namespace unitree_manager
