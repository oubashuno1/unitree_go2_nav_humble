#pragma once

#include "robot_interface.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

// ROS 2 Nav2 and Base messages
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/float32.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <atomic>
#include <mutex>
#include <vector>
#include <string>

namespace unitree_manager {

class C2Robot : public RobotInterface {
public:
    // We pass in a shared pointer to a node, but since C2 communicates across domains,
    // we actually need a dedicated ROS context/node for the robot communication.
    // To fit nicely into GatewayManager, C2Robot will create its own internal Node
    // using a separate context (or just a different domain ID if supported).
    C2Robot(std::shared_ptr<rclcpp::Node> rmf_node,
            const std::string& robot_name,
            const std::string& fleet_name,
            int robot_domain_id,
            const std::string& cmd_vel_topic = "cmd_vel",
            const std::string& pose_topic = "/amcl_pose",
            const std::string& battery_topic = "PowerVoltage");

    ~C2Robot() override;

    void init() override;

    void execute_path(const std::vector<rmf_fleet_msgs::msg::Location>& path, const std::string& task_id) override;

    void stop() override;

    void move(double vx, double vy, double vyaw) override;

    void move_to_pos(double x, double y, double yaw) override;

    void execute_action(const std::string& action, const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) override;

    // Overridden to support callback-based async completion for RMF dispenser/ingestor
    void execute_action_with_callback(
        const std::string& action, 
        const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params,
        std::function<void(bool, const std::string&)> callback) override;

    void populate_state(rmf_fleet_msgs::msg::RobotState& state) override;

    bool is_connected() override;

    double get_battery() override;

    void charge() override;

private:
    // Internal callbacks for robot state
    void amcl_pose_cb(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
    void battery_cb(const std_msgs::msg::Float32::SharedPtr msg);

    // Nav2 Action Callbacks
    void goal_response_callback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::FollowPath>::SharedPtr& goal_handle);
    void get_result_callback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::FollowPath>::WrappedResult& result);

    std::shared_ptr<rclcpp::Node> rmf_node_; // The main gateway node
    std::shared_ptr<rclcpp::Context> robot_context_;
    std::shared_ptr<rclcpp::Node> robot_node_; // The node communicating with the actual robot

    std::string robot_name_;
    std::string fleet_name_;
    int robot_domain_id_;

    // Publishers & Subscribers
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr battery_sub_;

    // Action Client
    rclcpp_action::Client<nav2_msgs::action::FollowPath>::SharedPtr follow_path_client_;
    rclcpp_action::ClientGoalHandle<nav2_msgs::action::FollowPath>::SharedPtr current_goal_handle_;

    // Service Clients for basic robot actions (if any remain on the base)
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr pick_red_client_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr place_red_client_;

    // Threading for the separate ROS context
    std::thread spin_thread_;
    std::atomic<bool> spinning_;

    // State Variables
    std::mutex state_mutex_;
    double x_ = 0.0;
    double y_ = 0.0;
    double yaw_ = 0.0;
    double battery_soc_ = 100.0;
    double v_min_ = 10.0;
    double v_max_ = 12.6;

    bool is_connected_ = false;
    rclcpp::Time last_msg_time_;
    rclcpp::Time goal_start_time_;

    std::string current_task_id_;
    
    // Robot Position
    std::vector<rmf_fleet_msgs::msg::Location> current_path_;
    size_t current_path_index_ = 0;
    std::atomic<bool> nav_goal_active_{false};
    
    // Service Concurrency Locks
    std::mutex service_mutex_;
    bool is_pick_service_active_ = false;
    bool is_place_service_active_ = false;
    
    uint32_t current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
};

} // namespace unitree_manager
