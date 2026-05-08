#include "unitree_b2_manager/gateway_manager.hpp"
#include "unitree_b2_manager/b2_robot.hpp"
#include "unitree_b2_manager/c2_robot.hpp"
#include "unitree_b2_manager/go2_robot.hpp"
#include "unitree_b2_manager/go2_nav2_robot.hpp"
#include "unitree_b2_manager/mock_payloads.hpp"

#include <chrono>
#include <cmath>
#include <queue>
#include <yaml-cpp/yaml.h>
#include <nlohmann/json.hpp>

using namespace std::chrono_literals;

namespace unitree_manager {

std::atomic<bool> g_is_online{true};

GatewayManager::GatewayManager() : Node("unitree_b2_manager") {
    // Parameters
    this->declare_parameter<std::string>("robot_model", "b2");
    this->declare_parameter<std::string>("robot_name", "b2_robot");
    this->declare_parameter<std::string>("fleet_name", "test_robot");
    this->declare_parameter<std::string>("network_interface", "");
    this->declare_parameter<std::string>("level_name", "L1");
    this->declare_parameter<int>("domain_id", 6);
    this->declare_parameter<int>("robot_domain_id", 99);
    this->declare_parameter<std::string>("dds_config_file", "");
    this->declare_parameter<std::string>("adapter_ns", "fleet_adapter");
    this->declare_parameter<std::string>("nav_graph_path", "");

    // Coordinate transformation parameters
    this->declare_parameter<double>("map_scale", 1.0);
    this->declare_parameter<double>("map_translation_x", 0.0);
    this->declare_parameter<double>("map_translation_y", 0.0);
    this->declare_parameter<double>("map_rotation", 0.0);

    // Offline charging parameters
    this->declare_parameter<double>("offline_battery_threshold", 20.0);
    this->declare_parameter<double>("charger_x", 0.0);
    this->declare_parameter<double>("charger_y", 0.0);
    this->declare_parameter<double>("charger_yaw", 0.0);
    this->declare_parameter<std::string>("charger_level", "L1");

    this->get_parameter("robot_name", robot_name_);
    this->get_parameter("fleet_name", fleet_name_);
    this->get_parameter("level_name", level_name_);
    this->get_parameter("adapter_ns", adapter_ns_);

    // Also add namespace to fleet_adapter topics to match C2
    if (!robot_name_.empty()) {
        adapter_ns_ = robot_name_;
    }

    this->get_parameter("map_scale", map_scale_);
    this->get_parameter("map_translation_x", map_translation_x_);
    this->get_parameter("map_translation_y", map_translation_y_);
    this->get_parameter("map_rotation", map_rotation_);

    std::string robot_model;
    this->get_parameter("robot_model", robot_model);
    std::string network_interface;
    this->get_parameter("network_interface", network_interface);
    int domain_id;
    this->get_parameter("domain_id", domain_id);
    int robot_domain_id;
    this->get_parameter("robot_domain_id", robot_domain_id);

    RCLCPP_INFO(this->get_logger(), "Params robot_model=%s robot_name=%s fleet_name=%s domain_id=%d robot_domain_id=%d iface=%s level=%s", 
                robot_model.c_str(), robot_name_.c_str(), fleet_name_.c_str(), domain_id, robot_domain_id, network_interface.c_str(), level_name_.c_str());

    std::string nav_graph_path;
    this->get_parameter("nav_graph_path", nav_graph_path);
    if (!nav_graph_path.empty()) {
        load_nav_graph(nav_graph_path);
    }

    RCLCPP_INFO(this->get_logger(), "Starting Gateway Manager for %s/%s", fleet_name_.c_str(), robot_name_.c_str());

    init_robot();
    init_payloads();

    // ROS 2 Publishers and Subscribers
    fleet_state_pub_ = this->create_publisher<rmf_fleet_msgs::msg::FleetState>("fleet_states", 10);
    workcell_state_pub_ = this->create_publisher<rmf_workcell_msgs::msg::WorkcellState>("workcell_states", 10);
    dispenser_state_pub_ = this->create_publisher<rmf_dispenser_msgs::msg::DispenserState>("dispenser_states", 10);
    dispenser_result_pub_ = this->create_publisher<rmf_dispenser_msgs::msg::DispenserResult>("dispenser_results", 10);
    ingestor_state_pub_ = this->create_publisher<rmf_ingestor_msgs::msg::IngestorState>("ingestor_states", 10);
    ingestor_result_pub_ = this->create_publisher<rmf_ingestor_msgs::msg::IngestorResult>("ingestor_results", 10);
    action_exec_pub_ = this->create_publisher<rmf_fleet_msgs::msg::ModeRequest>("/action_execution_notice", 10);
    path_req_pub_ = this->create_publisher<rmf_fleet_msgs::msg::PathRequest>("/robot_path_requests", 10);
    
    // Create publisher for Task API to allow canceling failed tasks
    rclcpp::QoS transient_qos = rclcpp::QoS(10).transient_local().reliable();
    task_api_pub_ = this->create_publisher<rmf_task_msgs::msg::ApiRequest>("task_api_requests", transient_qos);

    task_api_sub_ = this->create_subscription<rmf_task_msgs::msg::ApiRequest>(
        "task_api_requests", 10, std::bind(&GatewayManager::task_api_callback, this, std::placeholders::_1));

    const std::string path_topic = "/" + adapter_ns_+ "/robot_path_requests";
    path_req_sub_ = this->create_subscription<rmf_fleet_msgs::msg::PathRequest>(
        path_topic, 10, std::bind(&GatewayManager::path_request_callback, this, std::placeholders::_1));
    path_req_sub_root_ = this->create_subscription<rmf_fleet_msgs::msg::PathRequest>(
        "/robot_path_requests", 10, std::bind(&GatewayManager::path_request_callback, this, std::placeholders::_1));
    path_req_sub_robot_ = this->create_subscription<rmf_fleet_msgs::msg::PathRequest>(
        "/" + robot_name_ + "/robot_path_requests", 10, std::bind(&GatewayManager::path_request_callback, this, std::placeholders::_1));

    const std::string mode_topic = "/" + adapter_ns_ + "/robot_mode_requests";
    mode_req_sub_ = this->create_subscription<rmf_fleet_msgs::msg::ModeRequest>(
        mode_topic, 10, std::bind(&GatewayManager::mode_request_callback, this, std::placeholders::_1));
    mode_req_sub_root1_ = this->create_subscription<rmf_fleet_msgs::msg::ModeRequest>(
        "/robot_mode_requests", 10, std::bind(&GatewayManager::mode_request_callback, this, std::placeholders::_1));
    mode_req_sub_root2_ = this->create_subscription<rmf_fleet_msgs::msg::ModeRequest>(
        "robot_mode_requests", 10, std::bind(&GatewayManager::mode_request_callback, this, std::placeholders::_1));
    mode_req_sub_robot_ = this->create_subscription<rmf_fleet_msgs::msg::ModeRequest>(
        "/" + robot_name_ + "/robot_mode_requests", 10, std::bind(&GatewayManager::mode_request_callback, this, std::placeholders::_1));

    dispenser_req_sub_ = this->create_subscription<rmf_dispenser_msgs::msg::DispenserRequest>(
        "dispenser_requests", 10, std::bind(&GatewayManager::dispenser_request_callback, this, std::placeholders::_1));
    ingestor_req_sub_ = this->create_subscription<rmf_ingestor_msgs::msg::IngestorRequest>(
        "ingestor_requests", 10, std::bind(&GatewayManager::ingestor_request_callback, this, std::placeholders::_1));

    offline_plan_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/offline_patrol_plan", 10, std::bind(&GatewayManager::offline_plan_callback, this, std::placeholders::_1));

    level_set_sub_ = this->create_subscription<std_msgs::msg::String>(
        "set_level_name", 10, std::bind(&GatewayManager::level_set_callback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(100ms, std::bind(&GatewayManager::timer_callback, this));
    last_fleet_adapter_msg_time_ = this->now();

    RCLCPP_INFO(this->get_logger(), "Gateway Manager initialized.");
}

void GatewayManager::transform_rmf_to_robot(double rmf_x, double rmf_y, double& robot_x, double& robot_y) {
    // Apply translation and rotation from RMF coordinate to Robot coordinate
    // The fleet_adapter in full_control computes: robot_pos = _transform * map_pos
    // Where _transform is built using:
    // _transform.linear() = transform_scale * Eigen::Rotation2Dd(transform_yaw).toRotationMatrix();
    // _transform.translation() = Eigen::Vector2d(transform_x, transform_y);
    // Which means: robot_x = map_scale * (rmf_x * cos(yaw) - rmf_y * sin(yaw)) + trans_x
    //              robot_y = map_scale * (rmf_x * sin(yaw) + rmf_y * cos(yaw)) + trans_y
    // We must exactly mirror this logic here so that BFS fallback coordinates match adapter's expectations.

    double cos_r = std::cos(map_rotation_);
    double sin_r = std::sin(map_rotation_);
    
    robot_x = map_scale_ * (rmf_x * cos_r - rmf_y * sin_r) + map_translation_x_;
    robot_y = map_scale_ * (rmf_x * sin_r + rmf_y * cos_r) + map_translation_y_;
}

void GatewayManager::load_nav_graph(const std::string& yaml_path) {
    try {
        YAML::Node config = YAML::LoadFile(yaml_path);
        if (!config["levels"]) {
            RCLCPP_WARN(this->get_logger(), "Nav graph YAML has no 'levels' key.");
            return;
        }

        for (auto it = config["levels"].begin(); it != config["levels"].end(); ++it) {
            std::string level = it->first.as<std::string>();
            YAML::Node level_node = it->second;

            if (level_node["vertices"]) {
                const auto& vertices = level_node["vertices"];
                std::vector<GraphNode> nodes;
                for (size_t i = 0; i < vertices.size(); ++i) {
                    const auto& v = vertices[i];
                    if (v.IsSequence() && v.size() >= 2) {
                        GraphNode node;
                        double rmf_x = v[0].as<double>();
                        double rmf_y = v[1].as<double>();
                        
                        // Transform from RMF (Traffic Editor pixels/meters) to Robot world frame
                        transform_rmf_to_robot(rmf_x, rmf_y, node.x, node.y);
                        
                        node.is_charger = false;

                        if (v.size() > 2 && v[2].IsMap()) {
                            if (v[2]["name"]) {
                                node.name = v[2]["name"].as<std::string>();
                            }
                            if (v[2]["is_charger"] && v[2]["is_charger"].as<bool>()) {
                                node.is_charger = true;
                                charger_vertex_index_ = i;
                                charger_level_name_ = level;
                                RCLCPP_INFO(this->get_logger(), "Found charger at vertex %zu (%s) on level %s", i, node.name.c_str(), level.c_str());
                            }
                        }
                        nodes.push_back(node);
                    }
                }
                
                if (level_node["lanes"]) {
                    const auto& lanes = level_node["lanes"];
                    for (size_t i = 0; i < lanes.size(); ++i) {
                        const auto& lane = lanes[i];
                        if (lane.IsSequence() && lane.size() >= 2) {
                            int v1 = lane[0].as<int>();
                            int v2 = lane[1].as<int>();
                            if (v1 >= 0 && v1 < (int)nodes.size() && v2 >= 0 && v2 < (int)nodes.size()) {
                                nodes[v1].neighbors.push_back(v2);
                                // Assuming bidirectional for simplicity if properties not specified
                                // Usually RMF graph has bidirectional lanes as separate entries or properties
                                // To be safe we just add v2 as neighbor of v1. If bidirectional, YAML will have v2->v1 too.
                            }
                        }
                    }
                }
                nav_graphs_[level] = nodes;
            }
        }
        RCLCPP_INFO(this->get_logger(), "Successfully loaded nav graph from %s", yaml_path.c_str());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to load nav graph: %s", e.what());
    }
}

std::vector<rmf_fleet_msgs::msg::Location> GatewayManager::find_path_to_charger(const rmf_fleet_msgs::msg::RobotState& state) {
    std::vector<rmf_fleet_msgs::msg::Location> path;
    if (charger_vertex_index_ == -1 || nav_graphs_.find(charger_level_name_) == nav_graphs_.end()) {
        RCLCPP_WARN(this->get_logger(), "No charger found in nav graph!");
        return path;
    }

    std::string current_level = state.location.level_name;
    if (current_level.empty()) current_level = level_name_;

    // For simplicity, we assume single level navigation here
    if (current_level != charger_level_name_) {
        RCLCPP_WARN(this->get_logger(), "Robot is on level %s, but charger is on %s. Multi-level offline nav not supported yet.", 
                    current_level.c_str(), charger_level_name_.c_str());
        return path;
    }

    const auto& nodes = nav_graphs_[current_level];
    
    // 1. Find closest node to robot
    double min_dist = std::numeric_limits<double>::max();
    int start_idx = -1;
    for (size_t i = 0; i < nodes.size(); ++i) {
        double dx = nodes[i].x - state.location.x;
        double dy = nodes[i].y - state.location.y;
        double dist = std::hypot(dx, dy);
        if (dist < min_dist) {
            min_dist = dist;
            start_idx = i;
        }
    }

    if (start_idx == -1) return path;

    // 2. BFS / A* to find path
    std::vector<int> parent(nodes.size(), -1);
    std::queue<int> q;
    std::vector<bool> visited(nodes.size(), false);

    q.push(start_idx);
    visited[start_idx] = true;

    bool found = false;
    while (!q.empty()) {
        int u = q.front();
        q.pop();

        if (u == charger_vertex_index_) {
            found = true;
            break;
        }

        for (int v : nodes[u].neighbors) {
            if (!visited[v]) {
                visited[v] = true;
                parent[v] = u;
                q.push(v);
            }
        }
    }

    if (!found) {
        RCLCPP_WARN(this->get_logger(), "No path found to charger!");
        return path;
    }

    // 3. Reconstruct path
    std::vector<int> path_indices;
    int curr = charger_vertex_index_;
    while (curr != -1) {
        path_indices.push_back(curr);
        curr = parent[curr];
    }
    std::reverse(path_indices.begin(), path_indices.end());

    // 4. Convert to RMF locations
    // Note: The execute_path function of RobotInterface expects coordinates in Robot frame
    // so we can just pass node.x and node.y directly since they are already transformed.
    auto now = this->now();
    for (size_t i = 0; i < path_indices.size(); ++i) {
        int idx = path_indices[i];
        rmf_fleet_msgs::msg::Location loc;
        loc.x = nodes[idx].x;
        loc.y = nodes[idx].y;
        loc.level_name = current_level;
        
        // Calculate yaw pointing to next node
        if (i + 1 < path_indices.size()) {
            int next_idx = path_indices[i+1];
            loc.yaw = std::atan2(nodes[next_idx].y - nodes[idx].y, nodes[next_idx].x - nodes[idx].x);
        } else {
            loc.yaw = 0.0; // final yaw
        }
        
        // Mock time progression
        loc.t = now + rclcpp::Duration::from_seconds(i * 2);
        path.push_back(loc);
    }

    return path;
}

std::vector<rmf_fleet_msgs::msg::Location> GatewayManager::find_path_to_node(const rmf_fleet_msgs::msg::RobotState& state, const std::string& target_node_name) {
    std::vector<rmf_fleet_msgs::msg::Location> path;
    
    std::string current_level = state.location.level_name;
    if (current_level.empty()) current_level = level_name_;

    if (nav_graphs_.find(current_level) == nav_graphs_.end()) {
        RCLCPP_WARN(this->get_logger(), "No nav graph found for level %s!", current_level.c_str());
        return path;
    }

    const auto& nodes = nav_graphs_[current_level];
    
    int target_idx = -1;
    for (size_t i = 0; i < nodes.size(); ++i) {
        if (nodes[i].name == target_node_name) {
            target_idx = i;
            break;
        }
    }

    if (target_idx == -1) {
        RCLCPP_WARN(this->get_logger(), "Target node %s not found on level %s!", target_node_name.c_str(), current_level.c_str());
        return path;
    }

    // 1. Find closest node to robot
    double min_dist = std::numeric_limits<double>::max();
    int start_idx = -1;
    for (size_t i = 0; i < nodes.size(); ++i) {
        double dx = nodes[i].x - state.location.x;
        double dy = nodes[i].y - state.location.y;
        double dist = std::hypot(dx, dy);
        if (dist < min_dist) {
            min_dist = dist;
            start_idx = i;
        }
    }

    if (start_idx == -1) return path;

    // 2. BFS / A* to find path
    std::vector<int> parent(nodes.size(), -1);
    std::queue<int> q;
    std::vector<bool> visited(nodes.size(), false);

    q.push(start_idx);
    visited[start_idx] = true;

    bool found = false;
    while (!q.empty()) {
        int u = q.front();
        q.pop();

        if (u == target_idx) {
            found = true;
            break;
        }

        for (int v : nodes[u].neighbors) {
            if (!visited[v]) {
                visited[v] = true;
                parent[v] = u;
                q.push(v);
            }
        }
    }

        if (!found) {
            RCLCPP_WARN(this->get_logger(), "No BFS path found to %s! Start: %d, Target: %d", target_node_name.c_str(), start_idx, target_idx);
            return path;
        }

        // 3. Reconstruct path
        std::vector<int> path_indices;
        int curr = target_idx;
        while (curr != -1) {
            path_indices.push_back(curr);
            curr = parent[curr];
        }
        std::reverse(path_indices.begin(), path_indices.end());

        // 3. Convert to RMF locations
        auto now = this->now();
        for (size_t i = 0; i < path_indices.size(); ++i) {
            int idx = path_indices[i];
            rmf_fleet_msgs::msg::Location loc;
            loc.x = nodes[idx].x;
            loc.y = nodes[idx].y;
            loc.level_name = current_level;
            
            if (i + 1 < path_indices.size()) {
                int next_idx = path_indices[i+1];
                loc.yaw = std::atan2(nodes[next_idx].y - nodes[idx].y, nodes[next_idx].x - nodes[idx].x);
            } else {
                loc.yaw = 0.0;
            }
            
            loc.t = now + rclcpp::Duration::from_seconds(i * 2);
            path.push_back(loc);
        }

        return path;
}

void GatewayManager::init_robot() {
    std::string robot_model;
    this->get_parameter("robot_model", robot_model);
    
    std::string network_interface;
    this->get_parameter("network_interface", network_interface);
    int domain_id;
    this->get_parameter("domain_id", domain_id);
    std::string dds_config_file;
    this->get_parameter("dds_config_file", dds_config_file);

    RCLCPP_INFO(this->get_logger(), "init_robot called with robot_model=%s", robot_model.c_str());

    if (robot_model == "c2") {
        int robot_domain_id;
        this->get_parameter("robot_domain_id", robot_domain_id);
        
        robot_ = std::make_shared<C2Robot>(
            std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*){}), // Pass this node but don't delete it
            robot_name_, fleet_name_, robot_domain_id,
            "cmd_vel", "/amcl_pose", "PowerVoltage"
        );
        RCLCPP_INFO(this->get_logger(), "Initialized C2 Robot Manager on Domain ID: %d", robot_domain_id);
    } else if (robot_model == "go2") {
        robot_ = std::make_shared<Go2Robot>(
            std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*){}), // Pass this node but don't delete it
            robot_name_, fleet_name_, dds_config_file, domain_id, network_interface
        );
        RCLCPP_INFO(this->get_logger(), "Initialized Go2 Robot Manager");
    } else if (robot_model == "go2_nav2") {
        robot_ = std::make_shared<Go2Nav2Robot>(
            std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*){}),
            robot_name_, fleet_name_
        );
        RCLCPP_INFO(this->get_logger(), "Initialized Go2 Nav2 Robot Manager (uses Nav2 stack for navigation)");
    } else {
        // Default to B2Robot
        robot_ = std::make_shared<B2Robot>(
            std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*){}), // Pass this node but don't delete it
            robot_name_, fleet_name_, dds_config_file, domain_id, network_interface
        );
        RCLCPP_INFO(this->get_logger(), "Initialized B2 Robot Manager");
    }
    
    robot_->init();
}

void GatewayManager::init_payloads() {
    // Add mock payloads with EXACT names matching the building.yaml dispenser/ingestor names
    // This is required so that RMF knows these endpoints are online and available.
    auto pick_payload = std::make_shared<MockArmPayload>("pick_red", true);
    pick_payload->init(std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*){}));
    payloads_.push_back(pick_payload);

    auto place_payload = std::make_shared<MockArmPayload>("place_red", false);
    place_payload->init(std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*){}));
    payloads_.push_back(place_payload);

    // Also add the default "pickup" and "place" in case the user didn't recompile the map (.nav)
    auto pick_payload_old = std::make_shared<MockArmPayload>("pickup", true);
    pick_payload_old->init(std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*){}));
    payloads_.push_back(pick_payload_old);

    auto place_payload_old = std::make_shared<MockArmPayload>("place", false);
    place_payload_old->init(std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*){}));
    payloads_.push_back(place_payload_old);
    
    // Original camera payload
    auto camera = std::make_shared<MockCameraPayload>(robot_name_ + "_camera");
    camera->init(std::shared_ptr<rclcpp::Node>(this, [](rclcpp::Node*){}));
    payloads_.push_back(camera);
}
/**
 * @brief Check the health of the connection to the fleet adapter.
 */
void GatewayManager::check_connection_health() {
    //auto now = this->now();
    //double time_since_last_msg = (now - last_fleet_adapter_msg_time_).seconds();
    g_is_online = true;
    // The user wants to rely on g_is_online as the definitive flag, which can be modified by other modules.
    // For safety, we can also set it to false if fleet_adapter times out.
    // if (time_since_last_msg > 15.0 && g_is_online) {
    //     RCLCPP_WARN(this->get_logger(), "Connection to fleet adapter lost! Entering OFFLINE mode.");
    //     g_is_online = false;
    // } else if (time_since_last_msg <= 15.0 && !g_is_online) {
    //     RCLCPP_INFO(this->get_logger(), "Connection restored. Entering ONLINE mode.");
    //     g_is_online = true;
    //     is_offline_charging_ = false; // reset when back online
    //     offline_charge_cmd_sent_ = false;
    // }
}

void GatewayManager::timer_callback() {
    // Update payloads
    for (auto& payload : payloads_) {
        payload->update();
    }

    publish_fleet_state();
    publish_payload_states();
    
    check_connection_health();

    // Offline Autonomous Charging Logic
    if (!g_is_online) {
        double battery_threshold;
        this->get_parameter("offline_battery_threshold", battery_threshold);

        double current_battery = robot_->get_battery();
        if (current_battery < battery_threshold && !is_offline_charging_) {
            RCLCPP_WARN(this->get_logger(), "Low battery (%.1f%%) in offline mode! Initiating autonomous charging sequence.", current_battery);
            is_offline_charging_ = true;
            offline_charge_cmd_sent_ = false;

            rmf_fleet_msgs::msg::RobotState state;
            robot_->populate_state(state);
            std::vector<rmf_fleet_msgs::msg::Location> charge_path = find_path_to_charger(state);

            if (charge_path.empty()) {
                RCLCPP_WARN(this->get_logger(), "Could not find a valid path to charger in offline mode.");
            } else {
                RCLCPP_INFO(this->get_logger(), "Executing offline path to charger with %zu waypoints.", charge_path.size());
                robot_->execute_path(charge_path, "offline_charge_task");
            }
        }

        // Check if we arrived at charger during offline charging
        if (is_offline_charging_ && !offline_charge_cmd_sent_) {
            rmf_fleet_msgs::msg::RobotState state;
            robot_->populate_state(state);
            
            // If robot stopped moving (arrived at charger)
            if (state.mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_IDLE) {
                RCLCPP_INFO(this->get_logger(), "Arrived at charger location. Sending charge command.");
                robot_->charge();
                offline_charge_cmd_sent_ = true;
            }
        }
        
        // Reset charging state if battery is fully charged
        if (is_offline_charging_ && current_battery > 95.0) {
            RCLCPP_INFO(this->get_logger(), "Battery fully charged in offline mode. Resuming normal operations.");
            is_offline_charging_ = false;
            offline_charge_cmd_sent_ = false;
        }
    }

    // Offline Patrol Logic (Execution State Machine)
        if (is_offline_patrolling_ && !is_offline_charging_) {
            double current_battery = robot_->get_battery();
            double battery_threshold;
            this->get_parameter("offline_battery_threshold", battery_threshold);

            // Autonomous Low Battery Interruption
            if (current_battery < battery_threshold && current_patrol_state_ != CHARGING_INTERRUPT && current_patrol_state_ != PAUSED) {
                RCLCPP_WARN(this->get_logger(), "Low battery (%.1f%%) during offline patrol! Pausing patrol and going to charge.", current_battery);
                robot_->stop();
                previous_patrol_state_ = current_patrol_state_;
                if (previous_patrol_state_ == WAITING || previous_patrol_state_ == PERFORMING_ACTION) {
                    remaining_wait_duration_ = current_wait_duration_ - (this->now() - wait_start_time_).seconds();
                    if (remaining_wait_duration_ < 0) remaining_wait_duration_ = 0.1;
                }
                current_patrol_state_ = CHARGING_INTERRUPT;
                offline_charge_cmd_sent_ = false;

                rmf_fleet_msgs::msg::RobotState state;
                robot_->populate_state(state);
                std::vector<rmf_fleet_msgs::msg::Location> charge_path = find_path_to_charger(state);
                if (!charge_path.empty()) {
                    // Keep the original task_id so RMF doesn't think it failed
                    robot_->execute_path(charge_path, current_offline_task_.task_id);
                } else {
                    RCLCPP_WARN(this->get_logger(), "No path to charger found! Please manually intervene.");
                }
            }

            rmf_fleet_msgs::msg::RobotState state;
            robot_->populate_state(state);

            if (current_patrol_state_ == NAVIGATING) {
                // Check if robot has reached the destination
                // We must also verify the physical distance, because a failed Nav2 goal (Code 6) 
                // or a truncated path will also result in MODE_IDLE and an empty path.
                if (state.mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_IDLE && state.path.empty()) {
                    if (current_patrol_index_ < current_offline_task_.sequence.size()) {
                        const auto& target_wp = current_offline_task_.sequence[current_patrol_index_];
                        double dist = std::hypot(state.location.x - target_wp.x, state.location.y - target_wp.y);
                        
                        if (dist < 0.5) { // Arrival tolerance
                            RCLCPP_INFO(this->get_logger(), "Offline Patrol: Arrived at waypoint %zu (dist: %.2fm)", current_patrol_index_, dist);
                            execute_current_action();
                        } else {
                            // Robot stopped but is not at the destination! 
                            // This could be due to path slicing (>30 points) or a Nav2 failure (Code 6).
                            // We need to re-issue the path request to continue or retry.
                            static rclcpp::Time last_retry_time = this->now();
                            if ((this->now() - last_retry_time).seconds() > 2.0) {
                                RCLCPP_WARN(this->get_logger(), "Offline Patrol: Robot stopped but is %.2fm away from target %s. Retrying navigation...", dist, target_wp.waypoint_name.c_str());
                                advance_offline_patrol(); // Resend path
                                last_retry_time = this->now();
                            }
                        }
                    } else {
                        execute_current_action(); // Fallback
                    }
                }
            } 
            else if (current_patrol_state_ == WAITING || current_patrol_state_ == PERFORMING_ACTION) {
                auto now = this->now();
                double elapsed = (now - wait_start_time_).seconds();
                if (elapsed >= current_wait_duration_) {
                    RCLCPP_INFO(this->get_logger(), "Offline Patrol: Action/Wait completed.");
                    current_action_index_++;
                    execute_current_action();
                }
            }
            else if (current_patrol_state_ == PAUSED) {
                // Do nothing, wait for resume
            }
            else if (current_patrol_state_ == CHARGING_INTERRUPT) {
                if (!offline_charge_cmd_sent_) {
                    if (state.mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_IDLE && state.path.empty()) {
                        RCLCPP_INFO(this->get_logger(), "Offline Patrol Interruption: Arrived at charger. Charging...");
                        robot_->charge();
                        offline_charge_cmd_sent_ = true;
                    }
                } else {
                    if (current_battery > 95.0) {
                        RCLCPP_INFO(this->get_logger(), "Offline Patrol Interruption: Battery full. Resuming patrol.");
                        offline_charge_cmd_sent_ = false;
                        
                        // Resume logic
                        if (previous_patrol_state_ == NAVIGATING) {
                            current_patrol_state_ = NAVIGATING;
                            advance_offline_patrol();
                        } else if (previous_patrol_state_ == WAITING || previous_patrol_state_ == PERFORMING_ACTION) {
                            current_patrol_state_ = previous_patrol_state_;
                            current_wait_duration_ = remaining_wait_duration_;
                            wait_start_time_ = this->now();
                        } else {
                            current_patrol_state_ = IDLE;
                            advance_offline_patrol();
                        }
                    }
                }
            }
        }
}



void GatewayManager::offline_plan_callback(const std_msgs::msg::String::SharedPtr msg) {
    if (!robot_) return;

    try {
        auto json_data = nlohmann::json::parse(msg->data);

        // Emergency return handling via custom message could still be supported if needed,
        // but usually we just cancel current plan and rely on Fleet Adapter to send a new path.

        if (!json_data.contains("robot_name") || json_data["robot_name"] != robot_name_) {
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Received offline patrol plan for %s, task_id: %s", 
                    robot_name_.c_str(), json_data["task_id"].get<std::string>().c_str());

        current_offline_task_.task_id = json_data["task_id"];
        current_offline_task_.rounds_total = json_data.value("rounds_total", 1);
        current_offline_task_.sequence.clear();

        if (json_data.contains("sequence") && json_data["sequence"].is_array()) {
            for (const auto& item : json_data["sequence"]) {
                OfflineWaypoint wp;
                wp.map_name = item.value("map_name", "");
                wp.waypoint_name = item.value("waypoint_name", "");
                wp.x = item.value("x", 0.0);
                wp.y = item.value("y", 0.0);
                wp.yaw = item.value("yaw", 0.0);

                if (item.contains("actions") && item["actions"].is_array()) {
                    for (const auto& a : item["actions"]) {
                        OfflineAction action;
                        action.type = a.value("type", "");
                        action.duration = a.value("duration", 0.0);
                        if (a.contains("params")) {
                            action.params_json = a["params"].dump();
                        }
                        wp.actions.push_back(action);
                    }
                }
                current_offline_task_.sequence.push_back(wp);
            }
        }

        if (current_offline_task_.sequence.empty()) {
            RCLCPP_WARN(this->get_logger(), "Received empty sequence in offline plan.");
            return;
        }

        // Initialize state machine
        is_offline_patrolling_ = true;
        current_patrol_index_ = 0;
        current_action_index_ = 0;
        current_patrol_state_ = IDLE;

        // Stop current robot movement
        robot_->stop();

        // Start executing
        RCLCPP_INFO(this->get_logger(), "Offline patrol activated. Isolating from RMF normal PathRequests.");
        advance_offline_patrol();

    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse offline plan: %s", e.what());
    }
}

void GatewayManager::advance_offline_patrol() {
    if (!is_offline_patrolling_) return;

    if (current_patrol_index_ >= current_offline_task_.sequence.size()) {
        current_offline_task_.rounds_total--;
        if (current_offline_task_.rounds_total <= 0) {
            complete_offline_patrol();
            return;
        } else {
            RCLCPP_INFO(this->get_logger(), "Offline Patrol: Round finished. Remaining rounds: %d", current_offline_task_.rounds_total);
            current_patrol_index_ = 0;
        }
    }

    const auto& target_wp = current_offline_task_.sequence[current_patrol_index_];
    
    // Check if we need to chunk path to <= 30 points.
    // For now, since we only have the target waypoint, we just generate a path using our A* or just send the single point.
    // Wait, Unitree SDK needs a full path if we are navigating around obstacles.
    // Let's use our BFS nav graph to find the path to this point if possible, otherwise just send direct.
    
    std::vector<rmf_fleet_msgs::msg::Location> path_to_send;
    
    // Attempt graph search first
    rmf_fleet_msgs::msg::RobotState state;
    robot_->populate_state(state);
    
    // The target_wp.x and y are in ORIGINAL RMF MAP COORDINATES (since our recent fix in fleet_adapter).
    // Our find_path_to_node will internally convert RMF map coordinates to Robot coordinates
    // and generate the BFS path in Robot coordinates.
    path_to_send = find_path_to_node(state, target_wp.waypoint_name);
    
    if (path_to_send.empty()) {
        // Fallback: send direct point
        // Since target_wp.x and y are RMF coordinates, we MUST convert them to Robot coordinates here
        // before sending them directly to Nav2, otherwise the robot will go to the wrong physical location.
        double x_map = target_wp.x;
        double y_map = target_wp.y;
        double x_robot = 0.0, y_robot = 0.0;
        transform_rmf_to_robot(x_map, y_map, x_robot, y_robot);

        rmf_fleet_msgs::msg::Location loc;
        loc.x = x_robot;
        loc.y = y_robot;
        loc.yaw = target_wp.yaw; // Yaw isn't strictly translated in simple offset models, but BFS usually handles it
        loc.level_name = target_wp.map_name;
        path_to_send.push_back(loc);
        
        RCLCPP_WARN(this->get_logger(), "BFS path not found to %s. Using Fallback direct Robot coordinates (%.2f, %.2f)", 
                    target_wp.waypoint_name.c_str(), loc.x, loc.y);
    }
    
    // Chunking to <= 30 points is needed for Unitree TrajectoryFollow
    if (path_to_send.size() > 30) {
        // Simple truncation for now, or just send the first 30 points and let it replan.
        // Actually, Unitree's limit means we should only send 30 points at a time.
        // A robust chunking would maintain an internal navigation queue. 
        // For simplicity, we just truncate and when it reaches the end of the 30 points, the state machine will re-evaluate.
        // But the target wouldn't be reached.
        // To handle this, we can just send the first 30 points. The timer will check distance to target_wp.
        // We'll let `robot_->execute_path` handle it or we slice it here.
        path_to_send.resize(30);
    }

    RCLCPP_INFO(this->get_logger(), "Offline Patrol: Navigating to %s (index %zu)", target_wp.waypoint_name.c_str(), current_patrol_index_);
    robot_->execute_path(path_to_send, current_offline_task_.task_id);
    current_patrol_state_ = NAVIGATING;
}

void GatewayManager::execute_current_action() {
    if (current_patrol_index_ >= current_offline_task_.sequence.size()) return;
    
    const auto& target_wp = current_offline_task_.sequence[current_patrol_index_];
    
    if (current_action_index_ >= target_wp.actions.size()) {
        // All actions done, move to next waypoint
        current_patrol_index_++;
        current_action_index_ = 0;
        advance_offline_patrol();
        return;
    }

    const auto& action = target_wp.actions[current_action_index_];
    RCLCPP_INFO(this->get_logger(), "Executing action %s at %s", action.type.c_str(), target_wp.waypoint_name.c_str());

    if (action.type == "wait") {
        current_patrol_state_ = WAITING;
        wait_start_time_ = this->now();
        current_wait_duration_ = action.duration;
    } else {
        // Delegate to PayloadInterface if applicable, or handle here
        current_patrol_state_ = PERFORMING_ACTION;
        
        std::vector<rmf_fleet_msgs::msg::ModeParameter> params;
        rmf_fleet_msgs::msg::ModeParameter param;
        param.name = "params_json";
        param.value = action.params_json;
        params.push_back(param);

        bool handled_by_payload = false;
        if (action.type.find("arm_") == 0 && payloads_.size() > 0) {
            payloads_[0]->execute_action(action.type.substr(4), params);
            handled_by_payload = true;
        } else if (action.type.find("camera_") == 0 && payloads_.size() > 1) {
            payloads_[1]->execute_action(action.type.substr(7), params);
            handled_by_payload = true;
        }

        if (!handled_by_payload) {
             // For standard arm actions in offline patrol
             if (action.type == "pick_red" || action.type == "place_red" || action.type == "pickup" || action.type == "dropoff") {
                 // Generate a dummy GUID for the callback
                 std::string req_guid = "offline_patrol_" + std::to_string(this->now().nanoseconds());
                 std::string tgt_guid = action.type;
                 
                 robot_->execute_action_with_callback(action.type, params, 
                     [this, req_guid, tgt_guid](bool success, const std::string& message) {
                         if (success) {
                             RCLCPP_INFO(this->get_logger(), "Offline Patrol: Robot arm %s finished successfully.", tgt_guid.c_str());
                         } else {
                             RCLCPP_ERROR(this->get_logger(), "Offline Patrol: Robot arm %s failed: %s", tgt_guid.c_str(), message.c_str());
                         }
                         
                         // Clear the current wait duration to 0 so the timer instantly moves to the next waypoint
                         this->current_wait_duration_ = 0.0;
                         this->wait_start_time_ = this->now();
                     });
                     
                 wait_start_time_ = this->now();
                 // Set a very long timeout (e.g. 60 seconds) to prevent premature continuation. 
                 // The callback above will instantly cancel this wait upon actual hardware completion.
                 current_wait_duration_ = action.duration > 0 ? action.duration : 60.0; 
                 return;
             } else {
                 robot_->execute_action(action.type, params);
             }
        }

        wait_start_time_ = this->now();
        current_wait_duration_ = action.duration > 0 ? action.duration : 2.0; 
    }
}

void GatewayManager::complete_offline_patrol() {
    if (!is_offline_patrolling_) return;
    
    RCLCPP_INFO(this->get_logger(), "Offline Patrol [%s] fully completed!", current_offline_task_.task_id.c_str());
    
    is_offline_patrolling_ = false;
    current_patrol_state_ = IDLE;
    
    // Publish a dummy MODE_IDLE request back to ourselves and RMF to signify task completion
    // This allows the fleet adapter to know the robot is completely free
    rmf_fleet_msgs::msg::ModeRequest notice;
    notice.fleet_name = fleet_name_;
    notice.robot_name = robot_name_;
    notice.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
    notice.task_id = current_offline_task_.task_id; // MUST include task_id for RMF to match it!
    action_exec_pub_->publish(notice);
}
void GatewayManager::publish_fleet_state() {
    if (!robot_->is_connected()) return;

    rmf_fleet_msgs::msg::FleetState fleet_state;
    fleet_state.name = fleet_name_;

    rmf_fleet_msgs::msg::RobotState robot_state;
    robot_state.name = robot_name_;
    robot_state.location.level_name = level_name_;
    robot_state.location.t = this->now();

    robot_->populate_state(robot_state);

    fleet_state.robots.push_back(robot_state);
    fleet_state_pub_->publish(fleet_state);
}

void GatewayManager::publish_payload_states() {
    for (auto& payload : payloads_) {
        if (payload->is_connected()) {
            if (payload->is_workcell()) {
                workcell_state_pub_->publish(payload->get_workcell_state());
            }
            if (payload->is_dispenser()) {
                dispenser_state_pub_->publish(payload->get_dispenser_state());
            }
            if (payload->is_ingestor()) {
                ingestor_state_pub_->publish(payload->get_ingestor_state());
            }
        }
    }
}

void GatewayManager::path_request_callback(const rmf_fleet_msgs::msg::PathRequest::SharedPtr msg) {
    last_fleet_adapter_msg_time_ = this->now();

    if (msg->robot_name != robot_name_ || msg->fleet_name != fleet_name_)
        return;

    // Check if the incoming task ID matches the currently executing offline task ID.
    // If it's an offline task, we ignore standard path requests because we handle them internally via advance_offline_patrol.
    if (is_offline_patrolling_) {
        if (msg->task_id == current_offline_task_.task_id) {
            // Ignore the "placeholder" path requests sent by the adapter for this offline task
            return;
        } else {
            // A NEW task ID has arrived! This means the adapter has preempted our offline task
            // (e.g., an emergency return or a new user command). We MUST abort the offline patrol.
            
            // Note: Fleet adapter sends small 1-waypoint alignment paths which might trigger this.
            // Also in some modes, the adapter sends short multi-waypoint paths to align the robot before a payload action.
            // Let's check if it's a very short alignment path (e.g. distance < 0.5m), and if so, ignore it.
            bool is_short_alignment = true;
            if (msg->path.size() > 0) {
                rmf_fleet_msgs::msg::RobotState state;
                robot_->populate_state(state);
                double total_dist = 0.0;
                double last_x = state.location.x;
                double last_y = state.location.y;
                for (const auto& wp : msg->path) {
                    total_dist += std::hypot(wp.x - last_x, wp.y - last_y);
                    last_x = wp.x;
                    last_y = wp.y;
                }
                if (total_dist > 0.5) {
                    is_short_alignment = false;
                }
            }

            if (is_short_alignment) {
                RCLCPP_INFO(this->get_logger(), "Ignoring short alignment PathRequest task_id [%s] during offline patrol.", msg->task_id.c_str());
                return;
            }
            
            // Allow prefix-based exclusion for "wait." tasks
            if (msg->task_id.find("wait.") == 0) {
                RCLCPP_INFO(this->get_logger(), "Ignoring wait.* PathRequest task_id [%s] during offline patrol to prevent RMF from breaking the state machine.", msg->task_id.c_str());
                return;
            }

            if (current_patrol_state_ == PAUSED || current_patrol_state_ == CHARGING_INTERRUPT) {
                RCLCPP_INFO(this->get_logger(), "Executing preemptive PathRequest [%s] while offline patrol is paused/interrupted.", msg->task_id.c_str());
                robot_->execute_path(msg->path, msg->task_id);
                return;
            }
            
            // General ignore for all incoming PathRequests during an offline patrol
            // Unless it is a specific emergency return command, we want to fully isolate the robot.
            RCLCPP_WARN(this->get_logger(), "Ignoring incoming PathRequest [%s] because an offline patrol [%s] is currently active.", msg->task_id.c_str(), current_offline_task_.task_id.c_str());
            return;
            
            // The following abort code is now disabled because we want full isolation.
            // RCLCPP_WARN(this->get_logger(), "New PathRequest task_id [%s] preempted current offline task [%s]. Aborting offline patrol.",
            //             msg->task_id.c_str(), current_offline_task_.task_id.c_str());
            // is_offline_patrolling_ = false;
            // current_patrol_state_ = IDLE;
            // robot_->stop();
        }
    }

    if (!g_is_online) {
        RCLCPP_WARN(this->get_logger(), "Ignoring PathRequest because Gateway is physically offline (network disconnected).");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Received path request: %s with %zu waypoints", msg->task_id.c_str(), msg->path.size());

    if (!msg->path.empty() && !msg->path.front().level_name.empty()) {
        level_name_ = msg->path.front().level_name;
    }

    robot_->execute_path(msg->path, msg->task_id);
}

void GatewayManager::mode_request_callback(const rmf_fleet_msgs::msg::ModeRequest::SharedPtr msg) {
    last_fleet_adapter_msg_time_ = this->now();

    if (msg->robot_name != robot_name_ || msg->fleet_name != fleet_name_)
        return;

    // Check for high-priority emergency commands from fleet_adapter FIRST
    if (msg->mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_PERFORMING_ACTION || 
        msg->mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_DOCKING) {
        
        std::string action_name;
        for (const auto& param : msg->parameters) {
            if (param.name == "action") {
                action_name = param.value;
                break;
            }
        }
        
        // 1. Check for emergency return override
        if (action_name == "emergency_return") {
            RCLCPP_WARN(this->get_logger(), "EMERGENCY RETURN command received from fleet_adapter!");
            
            // Cancel current patrol immediately
            is_offline_patrolling_ = false;
            current_patrol_state_ = IDLE;
            
            robot_->stop();
            
            is_offline_charging_ = true;
            offline_charge_cmd_sent_ = false;
            
            rmf_fleet_msgs::msg::RobotState state;
            robot_->populate_state(state);
            std::vector<rmf_fleet_msgs::msg::Location> charge_path = find_path_to_charger(state);

            if (charge_path.empty()) {
                RCLCPP_WARN(this->get_logger(), "Could not find a valid path to charger for emergency return.");
            } else {
                RCLCPP_INFO(this->get_logger(), "Executing emergency return to charger with %zu waypoints.", charge_path.size());
                robot_->execute_path(charge_path, "emergency_return_task");
            }
            
            // Ack to fleet adapter
            rmf_fleet_msgs::msg::ModeRequest notice;
            notice.fleet_name = fleet_name_;
            notice.robot_name = robot_name_;
            notice.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
            notice.task_id = msg->task_id;
            action_exec_pub_->publish(notice);
            return;
        }

        // Check for patrol_control dummy action from fleet_adapter
        if (action_name == "patrol_control" || action_name == "pause" || action_name == "resume") {
            RCLCPP_INFO(this->get_logger(), "Received %s ModeRequest from fleet_adapter. ACKing immediately since it was handled via API interception.", action_name.c_str());
            rmf_fleet_msgs::msg::ModeRequest notice;
            notice.fleet_name = fleet_name_;
            notice.robot_name = robot_name_;
            // We should just ACK it as IDLE to complete the task lifecycle in RMF
            notice.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
            notice.task_id = msg->task_id;
            action_exec_pub_->publish(notice);
            return;
        }
        
        // 2. Check if this action is actually an embedded offline patrol task
        // If the business platform passes the JSON string inside the action field
        if (action_name.find("{\"tasks\":") == 0 || action_name.find("{") == 0) {
            RCLCPP_INFO(this->get_logger(), "Received offline patrol JSON from fleet_adapter action.");
            try {
                YAML::Node json_payload = YAML::Load(action_name);
                if (json_payload["tasks"] && json_payload["tasks"].IsSequence()) {
                    current_offline_task_.sequence.clear();
                    for (const auto& task_node : json_payload["tasks"]) {
                        OfflineWaypoint wp;
                        if (task_node["waypoint"]) wp.waypoint_name = task_node["waypoint"].as<std::string>();
                        if (task_node["action"]) {
                            OfflineAction a;
                            a.type = task_node["action"].as<std::string>();
                            wp.actions.push_back(a);
                        }
                        current_offline_task_.sequence.push_back(wp);
                    }
                    RCLCPP_INFO(this->get_logger(), "Successfully loaded %zu offline patrol tasks from fleet_adapter. Starting execution immediately.", current_offline_task_.sequence.size());
                    
                    if (!current_offline_task_.sequence.empty()) {
                        is_offline_patrolling_ = true;
                        current_patrol_index_ = 0;
                        current_patrol_state_ = IDLE;
                        robot_->stop();
                    }
                    
                    // Ack to fleet adapter so it doesn't block
                    rmf_fleet_msgs::msg::ModeRequest notice;
                    notice.fleet_name = fleet_name_;
                    notice.robot_name = robot_name_;
                    notice.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
                    action_exec_pub_->publish(notice);
                    return;
                }
            } catch (const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "Failed to parse JSON action from fleet_adapter: %s", e.what());
            }
        }
    }

    // Normal mode request logic (skip if offline patrolling and not an emergency)
    if (!g_is_online || is_offline_patrolling_) {
        RCLCPP_WARN(this->get_logger(), "Ignoring ModeRequest because Gateway is in OFFLINE mode or running an offline patrol.");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Received mode request: %u", msg->mode.mode);

    if (msg->mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_PAUSED || 
        msg->mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_IDLE) {
        robot_->stop();
    } else if (msg->mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_CHARGING) {
        RCLCPP_INFO(this->get_logger(), "Received charge request from fleet adapter.");
        if (is_offline_patrolling_ && current_patrol_state_ != CHARGING_INTERRUPT) {
            RCLCPP_WARN(this->get_logger(), "RMF requested charging. Interrupting offline patrol.");
            robot_->stop();
            previous_patrol_state_ = current_patrol_state_;
            if (previous_patrol_state_ == WAITING || previous_patrol_state_ == PERFORMING_ACTION) {
                remaining_wait_duration_ = current_wait_duration_ - (this->now() - wait_start_time_).seconds();
                if (remaining_wait_duration_ < 0) remaining_wait_duration_ = 0.1;
            }
            current_patrol_state_ = CHARGING_INTERRUPT;
            offline_charge_cmd_sent_ = false;

            rmf_fleet_msgs::msg::RobotState state;
            robot_->populate_state(state);
            std::vector<rmf_fleet_msgs::msg::Location> charge_path = find_path_to_charger(state);
            if (!charge_path.empty()) {
                robot_->execute_path(charge_path, current_offline_task_.task_id);
            }
        } else {
            robot_->charge();
        }
    } else if (msg->mode.mode == rmf_fleet_msgs::msg::RobotMode::MODE_DOCKING) {
        // Check if action is for a payload
        bool handled_by_payload = false;
        for (const auto& param : msg->parameters) {
            if (param.name == "action") {
                // If action targets payload, e.g. "arm_grab", "camera_capture"
                if (param.value.find("arm_") == 0) {
                    std::string payload_action = param.value.substr(4);
                    payloads_[0]->execute_action(payload_action, msg->parameters);
                    handled_by_payload = true;
                } else if (param.value.find("camera_") == 0) {
                    std::string payload_action = param.value.substr(7);
                    payloads_[1]->execute_action(payload_action, msg->parameters);
                    handled_by_payload = true;
                }
            }
        }

        if (!handled_by_payload) {
            // Action is for the robot base
            for (const auto& param : msg->parameters) {
                if (param.name == "action") {
                    robot_->execute_action(param.value, msg->parameters);
                }
            }
        }
        
        // Notify action completed (stub implementation for immediate completion)
        rmf_fleet_msgs::msg::ModeRequest notice;
        notice.fleet_name = fleet_name_;
        notice.robot_name = robot_name_;
        notice.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
        action_exec_pub_->publish(notice);
    }
}

void GatewayManager::level_set_callback(const std_msgs::msg::String::SharedPtr msg) {
    if (!msg->data.empty()) {
        level_name_ = msg->data;
    }
}

void GatewayManager::dispenser_request_callback(const rmf_dispenser_msgs::msg::DispenserRequest::SharedPtr msg) {
    // If the request is for our robot arm (pickup or pick_red)
    if (msg->target_guid == "pickup" || msg->target_guid == "pick_red") {
        
        // [Anti-Reentrancy Debounce Lock]
        static std::string last_processed_guid = "";
        static rclcpp::Time last_processed_time = this->now();
        if (msg->request_guid == last_processed_guid && (this->now() - last_processed_time).seconds() < 20.0) {
            return; // Completely ignore identical requests within 20 seconds
        }
        last_processed_guid = msg->request_guid;
        last_processed_time = this->now();

        // [Anti-Reentrancy Check]
        for (auto& payload : payloads_) {
            if (payload->get_guid() == msg->target_guid) {
                auto mock_arm = std::dynamic_pointer_cast<MockArmPayload>(payload);
                if (mock_arm && mock_arm->get_workcell_state().mode == rmf_workcell_msgs::msg::WorkcellState::BUSY) {
                    // Check if it's the exact same request we are currently processing
                    // If the request_guid is different, RMF might have canceled the old one and started a new one
                    // But if the arm is truly physically busy, we must reject it.
                    RCLCPP_WARN(this->get_logger(), "[%s] Arm is already BUSY. Ignoring duplicate request from RMF.", msg->request_guid.c_str());
                    // Still send ACK so RMF doesn't get confused, but don't call the robot service again
                    rmf_dispenser_msgs::msg::DispenserResult result;
                    result.request_guid = msg->request_guid;
                    result.source_guid = msg->target_guid;
                    result.status = rmf_dispenser_msgs::msg::DispenserResult::ACKNOWLEDGED;
                    result.time = this->now();
                    dispenser_result_pub_->publish(result);
                    return;
                }
            }
        }
        
        // If we are currently running an offline patrol, we should ideally ignore RMF's separate dispenser request 
        // if it overlaps with our offline sequence. But here RMF might send an isolated payload request.
        if (is_offline_patrolling_) {
             RCLCPP_WARN(this->get_logger(), "Received DispenserRequest [%s] while offline patrolling. This shouldn't happen unless preempted. Ignoring.", msg->request_guid.c_str());
             return;
        }

        RCLCPP_INFO(this->get_logger(), "[%s] Received dispenser request for %s. Triggering robot arm (pick_red)...", msg->request_guid.c_str(), msg->target_guid.c_str());
        
        // Immediately ACK the request
        rmf_dispenser_msgs::msg::DispenserResult result;
        result.request_guid = msg->request_guid;
        result.source_guid = msg->target_guid;
        result.status = rmf_dispenser_msgs::msg::DispenserResult::ACKNOWLEDGED;
        result.time = this->now();
        dispenser_result_pub_->publish(result);
        
        // Call the robot's arm pick action asynchronously and wait for completion
        std::vector<rmf_fleet_msgs::msg::ModeParameter> params;
        for (const auto& item : msg->items) {
            rmf_fleet_msgs::msg::ModeParameter param;
            param.name = item.type_guid;
            param.value = std::to_string(item.quantity);
            params.push_back(param);
        }
        
        // Store msg details for the callback
        std::string req_guid = msg->request_guid;
        std::string tgt_guid = msg->target_guid;
        
        // 【关键修复】：提前将状态设为 BUSY，防止在异步调用期间，其他线程检查到状态为 IDLE
        for (auto& payload : payloads_) {
            if (payload->get_guid() == msg->target_guid) {
                auto mock_arm = std::dynamic_pointer_cast<MockArmPayload>(payload);
                if (mock_arm) {
                    mock_arm->execute_action("dispense", params, req_guid);
                }
            }
        }
        
        // Immediately publish state so RMF knows we are busy NOW
        publish_payload_states();
        
        robot_->execute_action_with_callback("pick_red", params, 
            [this, req_guid, tgt_guid](bool success, const std::string& message) {
                this->on_pick_red_completed(success, message, req_guid, tgt_guid);
            });
            
        return;
    }
    
    // Existing payload logic
    for (auto& payload : payloads_) {
        if (payload->is_dispenser() && payload->get_guid() == msg->target_guid) {
            RCLCPP_INFO(this->get_logger(), "Received dispenser request for %s", msg->target_guid.c_str());
            
            // Map the request to a payload action
            std::vector<rmf_fleet_msgs::msg::ModeParameter> params;
            // Add items from request to params if needed
            for (const auto& item : msg->items) {
                rmf_fleet_msgs::msg::ModeParameter param;
                param.name = item.type_guid;
                param.value = std::to_string(item.quantity);
                params.push_back(param);
            }
            
            payload->execute_action("dispense", params);
            
            // Immediately ACK the request
            rmf_dispenser_msgs::msg::DispenserResult result;
            result.request_guid = msg->request_guid;
            result.source_guid = msg->target_guid;
            result.status = rmf_dispenser_msgs::msg::DispenserResult::ACKNOWLEDGED;
            result.time = this->now();
            dispenser_result_pub_->publish(result);
            
            // Note: A more complete implementation would track the request_guid 
            // and publish SUCCESS when the payload finishes updating.
            // For now we mock immediate execution.
        }
    }
}

void GatewayManager::ingestor_request_callback(const rmf_ingestor_msgs::msg::IngestorRequest::SharedPtr msg) {
    // If the request is for our robot arm (dropoff/place)
    if (msg->target_guid == "place" || msg->target_guid == "place_red") {
        
        // [Anti-Reentrancy Debounce Lock]
        static std::string last_processed_guid = "";
        static rclcpp::Time last_processed_time = this->now();
        if (msg->request_guid == last_processed_guid && (this->now() - last_processed_time).seconds() < 20.0) {
            return; // Completely ignore identical requests within 20 seconds
        }
        last_processed_guid = msg->request_guid;
        last_processed_time = this->now();

        // [Anti-Reentrancy Check]
        for (auto& payload : payloads_) {
            if (payload->get_guid() == msg->target_guid) {
                auto mock_arm = std::dynamic_pointer_cast<MockArmPayload>(payload);
                if (mock_arm && mock_arm->get_workcell_state().mode == rmf_workcell_msgs::msg::WorkcellState::BUSY) {
                    RCLCPP_WARN(this->get_logger(), "[%s] Arm is already BUSY. Ignoring duplicate request from RMF.", msg->request_guid.c_str());
                    // Still send ACK so RMF doesn't get confused, but don't call the robot service again
                    rmf_ingestor_msgs::msg::IngestorResult result;
                    result.request_guid = msg->request_guid;
                    result.source_guid = msg->target_guid;
                    result.status = rmf_ingestor_msgs::msg::IngestorResult::ACKNOWLEDGED;
                    result.time = this->now();
                    ingestor_result_pub_->publish(result);
                    return;
                }
            }
        }
        
        if (is_offline_patrolling_) {
             RCLCPP_WARN(this->get_logger(), "Received IngestorRequest [%s] while offline patrolling. Ignoring.", msg->request_guid.c_str());
             return;
        }
        
        RCLCPP_INFO(this->get_logger(), "[%s] Received ingestor request for %s. Triggering robot arm (place_red)...", msg->request_guid.c_str(), msg->target_guid.c_str());
        
        rmf_ingestor_msgs::msg::IngestorResult result;
        result.request_guid = msg->request_guid;
        result.source_guid = msg->target_guid;
        result.status = rmf_ingestor_msgs::msg::IngestorResult::ACKNOWLEDGED;
        result.time = this->now();
        ingestor_result_pub_->publish(result);
        
        // Call the robot's arm place action asynchronously and wait for completion
        std::vector<rmf_fleet_msgs::msg::ModeParameter> params;
        for (const auto& item : msg->items) {
            rmf_fleet_msgs::msg::ModeParameter param;
            param.name = item.type_guid;
            param.value = std::to_string(item.quantity);
            params.push_back(param);
        }
        
        std::string req_guid = msg->request_guid;
        std::string tgt_guid = msg->target_guid;
        
        // Set payload state to BUSY before calling the robot arm
        for (auto& payload : payloads_) {
            if (payload->get_guid() == msg->target_guid) {
                auto mock_arm = std::dynamic_pointer_cast<MockArmPayload>(payload);
                if (mock_arm) {
                    mock_arm->execute_action("ingest", params, req_guid);
                }
            }
        }
        
        // Immediately publish state so RMF knows we are busy NOW
        publish_payload_states();
        
        robot_->execute_action_with_callback("place_red", params, 
            [this, req_guid, tgt_guid](bool success, const std::string& message) {
                this->on_place_red_completed(success, message, req_guid, tgt_guid);
            });
            
        return;
    }
    
    // Existing payload logic
    for (auto& payload : payloads_) {
        if (payload->is_ingestor() && payload->get_guid() == msg->target_guid) {
            RCLCPP_INFO(this->get_logger(), "Received ingestor request for %s", msg->target_guid.c_str());
            
            std::vector<rmf_fleet_msgs::msg::ModeParameter> params;
            for (const auto& item : msg->items) {
                rmf_fleet_msgs::msg::ModeParameter param;
                param.name = item.type_guid;
                param.value = std::to_string(item.quantity);
                params.push_back(param);
            }
            
            payload->execute_action("ingest", params);
            
            rmf_ingestor_msgs::msg::IngestorResult result;
            result.request_guid = msg->request_guid;
            result.source_guid = msg->target_guid;
            result.status = rmf_ingestor_msgs::msg::IngestorResult::ACKNOWLEDGED;
            result.time = this->now();
            ingestor_result_pub_->publish(result);
        }
    }
}

void GatewayManager::on_pick_red_completed(bool success, const std::string& message, const std::string& request_guid, const std::string& target_guid) {
    rmf_dispenser_msgs::msg::DispenserResult result;
    result.request_guid = request_guid;
    result.source_guid = target_guid;
    
    if (success) {
        result.status = rmf_dispenser_msgs::msg::DispenserResult::SUCCESS;
        RCLCPP_INFO(this->get_logger(), "Robot arm finished pick_red. Publishing SUCCESS to RMF.");
    } else {
        result.status = rmf_dispenser_msgs::msg::DispenserResult::FAILED;
        RCLCPP_ERROR(this->get_logger(), "Robot arm failed pick_red: %s. Publishing FAILED to RMF.", message.c_str());
        
        // Let's also forcefully cancel the current task so RMF doesn't wait indefinitely
        cancel_current_task();
    }

    // Always reset payload state to IDLE after the arm service completes (whether success or failure)
    for (auto& payload : payloads_) {
        if (payload->get_guid() == target_guid) {
            auto mock_arm = std::dynamic_pointer_cast<MockArmPayload>(payload);
            if (mock_arm) {
                mock_arm->set_idle();
            }
        }
    }
    publish_payload_states(); // publish state right away
    
    result.time = this->now();
    dispenser_result_pub_->publish(result);
}

void GatewayManager::on_place_red_completed(bool success, const std::string& message, const std::string& request_guid, const std::string& target_guid) {
    rmf_ingestor_msgs::msg::IngestorResult result;
    result.request_guid = request_guid;
    result.source_guid = target_guid;
    
    if (success) {
        result.status = rmf_ingestor_msgs::msg::IngestorResult::SUCCESS;
        RCLCPP_INFO(this->get_logger(), "Robot arm finished place_red. Publishing SUCCESS to RMF.");
    } else {
        result.status = rmf_ingestor_msgs::msg::IngestorResult::FAILED;
        RCLCPP_ERROR(this->get_logger(), "Robot arm failed place_red: %s. Publishing FAILED to RMF.", message.c_str());
        
        // Let's also forcefully cancel the current task so RMF doesn't wait indefinitely
        cancel_current_task();
    }

    // Always reset payload state to IDLE after the arm service completes (whether success or failure)
    for (auto& payload : payloads_) {
        if (payload->get_guid() == target_guid) {
            auto mock_arm = std::dynamic_pointer_cast<MockArmPayload>(payload);
            if (mock_arm) {
                mock_arm->set_idle();
            }
        }
    }
    publish_payload_states(); // publish state right away
    
    result.time = this->now();
    ingestor_result_pub_->publish(result);
}

void GatewayManager::task_api_callback(const rmf_task_msgs::msg::ApiRequest::SharedPtr msg) {
    try {
        auto json_data = nlohmann::json::parse(msg->json_msg);
        if (json_data.value("type", "") == "dispatch_task_request") {
            auto req = json_data["request"];
            if (req.value("category", "") == "patrol_control") {
                std::string cmd = req["description"].value("command", "");
                std::string target_robot = req["description"].value("robot_name", "");
                
                // If a specific robot is targeted and it's not us, ignore
                if (!target_robot.empty() && target_robot != robot_name_) {
                    return;
                }

                RCLCPP_INFO(this->get_logger(), "Intercepted patrol_control API request: %s", cmd.c_str());

                if (cmd == "pause") {
                    if (is_offline_patrolling_ && current_patrol_state_ != PAUSED) {
                        RCLCPP_INFO(this->get_logger(), "PAUSING offline patrol via API command.");
                        robot_->stop();
                        previous_patrol_state_ = current_patrol_state_;
                        
                        // If we were waiting, calculate remaining wait time
                        if (previous_patrol_state_ == WAITING || previous_patrol_state_ == PERFORMING_ACTION) {
                            remaining_wait_duration_ = current_wait_duration_ - (this->now() - wait_start_time_).seconds();
                            if (remaining_wait_duration_ < 0) remaining_wait_duration_ = 0.1;
                        }
                        
                        current_patrol_state_ = PAUSED;
                    }
                } 
                else if (cmd == "resume") {
                    if (is_offline_patrolling_ && current_patrol_state_ == PAUSED) {
                        RCLCPP_INFO(this->get_logger(), "RESUMING offline patrol via API command.");
                        
                        if (previous_patrol_state_ == NAVIGATING) {
                            current_patrol_state_ = NAVIGATING;
                            advance_offline_patrol(); // Resends the path to the current waypoint
                        } else if (previous_patrol_state_ == WAITING || previous_patrol_state_ == PERFORMING_ACTION) {
                            current_patrol_state_ = previous_patrol_state_;
                            current_wait_duration_ = remaining_wait_duration_;
                            wait_start_time_ = this->now();
                            // Note: if it was PERFORMING_ACTION (like a pick/place), it might need to re-trigger the action,
                            // but since the robot arm/action logic is already handling it, simply restoring state might be enough.
                            // If you need to re-trigger the action, you would add that logic here.
                        } else {
                            current_patrol_state_ = IDLE;
                            advance_offline_patrol();
                        }
                    } else if (!is_offline_patrolling_) {
                        RCLCPP_WARN(this->get_logger(), "Received RESUME but there is no active offline patrol.");
                    } else {
                        RCLCPP_WARN(this->get_logger(), "Received RESUME but patrol is not paused. Ignoring.");
                    }
                    
                    // Note: Always respond to resume command to RMF API to prevent failure status
                    // Even if we ignored it or were not paused, tell RMF it was "handled"
                    rmf_fleet_msgs::msg::ModeRequest notice;
                    notice.fleet_name = fleet_name_;
                    notice.robot_name = robot_name_;
                    notice.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
                    
                    // We need to parse task_id from request. 
                    // Actually, for API requests, RMF handles the task lifecycle. 
                    // No need to send ModeRequest for API intercepted commands since fleet_adapter will also process it and we ACk it there.
                }
                else if (cmd == "stop") {
                    if (is_offline_patrolling_) {
                        RCLCPP_INFO(this->get_logger(), "STOPPING offline patrol via API command.");
                        robot_->stop();
                        is_offline_patrolling_ = false;
                        current_patrol_state_ = IDLE;
                        
                        // Cancel the task in RMF Core so it doesn't wait indefinitely
                        cancel_current_task();
                        
                        // Let RMF know the robot is free and the action is done.
                        rmf_fleet_msgs::msg::ModeRequest notice;
                        notice.fleet_name = fleet_name_;
                        notice.robot_name = robot_name_;
                        notice.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
                        action_exec_pub_->publish(notice);
                        
                        // Also explicitly send an empty path to make RMF stop waiting for path completion
                        rmf_fleet_msgs::msg::PathRequest path_clear;
                        path_clear.fleet_name = fleet_name_;
                        path_clear.robot_name = robot_name_;
                        path_clear.task_id = current_offline_task_.task_id;
                        path_req_pub_->publish(path_clear);
                    }
                }
            }
        }
    } catch (const std::exception& e) {
        // Ignore JSON parse errors for non-dispatch messages
    }
}

void GatewayManager::cancel_current_task() {
    rmf_fleet_msgs::msg::RobotState state;
    robot_->populate_state(state);
    
    if (!state.task_id.empty()) {
        RCLCPP_WARN(this->get_logger(), "Canceling current task %s via API or internal logic", state.task_id.c_str());
        
        rmf_task_msgs::msg::ApiRequest msg;
        msg.request_id = "cancel_task_" + std::to_string(this->now().nanoseconds());
        
        nlohmann::json payload;
        payload["type"] = "cancel_task_request";
        payload["task_id"] = state.task_id;
        
        msg.json_msg = payload.dump();
        task_api_pub_->publish(msg);
    }
}

} // namespace unitree_manager
