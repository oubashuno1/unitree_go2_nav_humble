#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rmf_fleet_msgs/msg/fleet_state.hpp>
#include <rmf_fleet_msgs/msg/path_request.hpp>
#include <rmf_fleet_msgs/msg/mode_request.hpp>
#include <rmf_workcell_msgs/msg/workcell_state.hpp>
#include <rmf_dispenser_msgs/msg/dispenser_state.hpp>
#include <rmf_dispenser_msgs/msg/dispenser_request.hpp>
#include <rmf_dispenser_msgs/msg/dispenser_result.hpp>
#include <rmf_ingestor_msgs/msg/ingestor_state.hpp>
#include <rmf_ingestor_msgs/msg/ingestor_request.hpp>
#include <rmf_ingestor_msgs/msg/ingestor_result.hpp>
#include <std_msgs/msg/string.hpp>
#include <rmf_task_msgs/msg/api_request.hpp>

#include "robot_interface.hpp"
#include "payload_interface.hpp"

#include <memory>
#include <vector>
#include <string>
#include <atomic>
#include <unordered_map>



namespace unitree_manager {

// Global variable to indicate if the robot is online with RMF
extern std::atomic<bool> g_is_online;

struct GraphNode {
    double x;
    double y;
    std::string name;
    bool is_charger;
    std::vector<int> neighbors;
};

struct OfflineAction {
    std::string type;
    double duration = 0.0;
    std::string params_json;
};

struct OfflineWaypoint {
    std::string map_name;
    std::string waypoint_name;
    double x;
    double y;
    double yaw;
    std::vector<OfflineAction> actions;
};

struct PatrolTask {
    std::string task_id;
    int rounds_total;
    std::vector<OfflineWaypoint> sequence;
};

class GatewayManager : public rclcpp::Node {
public:
    GatewayManager();

private:
    void init_robot();
    void init_payloads();
    void timer_callback();
    
    void path_request_callback(const rmf_fleet_msgs::msg::PathRequest::SharedPtr msg);
    void mode_request_callback(const rmf_fleet_msgs::msg::ModeRequest::SharedPtr msg);
    void level_set_callback(const std_msgs::msg::String::SharedPtr msg);
    void dispenser_request_callback(const rmf_dispenser_msgs::msg::DispenserRequest::SharedPtr msg);
    void ingestor_request_callback(const rmf_ingestor_msgs::msg::IngestorRequest::SharedPtr msg);
    void task_api_callback(const rmf_task_msgs::msg::ApiRequest::SharedPtr msg);

    void offline_plan_callback(const std_msgs::msg::String::SharedPtr msg);

    void publish_fleet_state();
    void publish_payload_states();
    
    void cancel_current_task();

    // Connection monitoring
    void check_connection_health();

    // Nav graph parsing and pathfinding
    void load_nav_graph(const std::string& yaml_path);
    std::vector<rmf_fleet_msgs::msg::Location> find_path_to_charger(const rmf_fleet_msgs::msg::RobotState& state);
    std::vector<rmf_fleet_msgs::msg::Location> find_path_to_node(const rmf_fleet_msgs::msg::RobotState& state, const std::string& target_node_name);

    // Coordinate transformation
    void transform_rmf_to_robot(double rmf_x, double rmf_y, double& robot_x, double& robot_y);

    // Callbacks for action execution
    void on_pick_red_completed(bool success, const std::string& message, const std::string& request_guid, const std::string& target_guid);
    void on_place_red_completed(bool success, const std::string& message, const std::string& request_guid, const std::string& target_guid);

    std::string robot_name_;
    std::string fleet_name_;
    std::string level_name_;
    std::string adapter_ns_;
    
    // Coordinate transform params
    double map_scale_ = 1.0;
    double map_translation_x_ = 0.0;
    double map_translation_y_ = 0.0;
    double map_rotation_ = 0.0;

    rclcpp::Time last_fleet_adapter_msg_time_;
    bool is_offline_charging_ = false;
    bool offline_charge_cmd_sent_ = false;

    std::unordered_map<std::string, std::vector<GraphNode>> nav_graphs_; // level_name -> nodes
    int charger_vertex_index_ = -1;
    std::string charger_level_name_;

    // Offline patrol state machine
    PatrolTask current_offline_task_;
    bool is_offline_patrolling_ = false;
    size_t current_patrol_index_ = 0;
    size_t current_action_index_ = 0;
    enum PatrolState {
        IDLE,
        NAVIGATING,
        PERFORMING_ACTION,
        WAITING,
        PAUSED,
        CHARGING_INTERRUPT
    };
    PatrolState current_patrol_state_ = IDLE;
    PatrolState previous_patrol_state_ = IDLE;
    
    rclcpp::Time wait_start_time_;
    double current_wait_duration_ = 0.0;
    double remaining_wait_duration_ = 0.0;
    
    void advance_offline_patrol();
    void execute_current_action();
    void complete_offline_patrol();

    std::shared_ptr<RobotInterface> robot_;
    std::vector<std::shared_ptr<PayloadInterface>> payloads_;

    rclcpp::Publisher<rmf_fleet_msgs::msg::FleetState>::SharedPtr fleet_state_pub_;
    rclcpp::Publisher<rmf_workcell_msgs::msg::WorkcellState>::SharedPtr workcell_state_pub_;
    rclcpp::Publisher<rmf_dispenser_msgs::msg::DispenserState>::SharedPtr dispenser_state_pub_;
    rclcpp::Publisher<rmf_dispenser_msgs::msg::DispenserResult>::SharedPtr dispenser_result_pub_;
    rclcpp::Publisher<rmf_ingestor_msgs::msg::IngestorState>::SharedPtr ingestor_state_pub_;
    rclcpp::Publisher<rmf_ingestor_msgs::msg::IngestorResult>::SharedPtr ingestor_result_pub_;
    rclcpp::Publisher<rmf_fleet_msgs::msg::ModeRequest>::SharedPtr action_exec_pub_;
    rclcpp::Publisher<rmf_fleet_msgs::msg::PathRequest>::SharedPtr path_req_pub_;
    rclcpp::Publisher<rmf_task_msgs::msg::ApiRequest>::SharedPtr task_api_pub_;

    rclcpp::Subscription<rmf_fleet_msgs::msg::PathRequest>::SharedPtr path_req_sub_;
    rclcpp::Subscription<rmf_fleet_msgs::msg::PathRequest>::SharedPtr path_req_sub_root_;
    rclcpp::Subscription<rmf_fleet_msgs::msg::PathRequest>::SharedPtr path_req_sub_robot_;
    rclcpp::Subscription<rmf_fleet_msgs::msg::ModeRequest>::SharedPtr mode_req_sub_;
    rclcpp::Subscription<rmf_fleet_msgs::msg::ModeRequest>::SharedPtr mode_req_sub_root1_;
    rclcpp::Subscription<rmf_fleet_msgs::msg::ModeRequest>::SharedPtr mode_req_sub_root2_;
    rclcpp::Subscription<rmf_fleet_msgs::msg::ModeRequest>::SharedPtr mode_req_sub_robot_;
    rclcpp::Subscription<rmf_dispenser_msgs::msg::DispenserRequest>::SharedPtr dispenser_req_sub_;
    rclcpp::Subscription<rmf_ingestor_msgs::msg::IngestorRequest>::SharedPtr ingestor_req_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr offline_plan_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr level_set_sub_;

    rclcpp::Subscription<rmf_task_msgs::msg::ApiRequest>::SharedPtr task_api_sub_;

    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace unitree_manager
