#pragma once

#include "robot_interface.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <unitree_go/msg/low_state.hpp>

#include <mutex>
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

namespace unitree_manager {

class Go2Nav2Robot : public RobotInterface {
public:
    Go2Nav2Robot(std::shared_ptr<rclcpp::Node> node,
                 const std::string& robot_name,
                 const std::string& fleet_name);

    ~Go2Nav2Robot() override;

    void init() override;

    void execute_path(const std::vector<rmf_fleet_msgs::msg::Location>& path,
                      const std::string& task_id) override;

    void stop() override;

    void execute_action(const std::string& action,
                        const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) override;

    void populate_state(rmf_fleet_msgs::msg::RobotState& state) override;

    bool is_connected() override;

    double get_battery() override;

    void charge() override;

private:
    // Navigation mode
    enum class NavMode { NAVIGATE_TO_POSE, FOLLOW_PATH };
    NavMode nav_mode_ = NavMode::NAVIGATE_TO_POSE;

    // NavigateToPose action client
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    // FollowPath action client
    using FollowPath = nav2_msgs::action::FollowPath;
    using GoalHandleFollowPath = rclcpp_action::ClientGoalHandle<FollowPath>;

    void send_next_waypoint();
    void send_follow_path();
    void cancel_current_goal();
    bool get_robot_pose(double& x, double& y, double& yaw);

    // NavigateToPose callbacks
    void goal_response_callback(
        const GoalHandleNavigateToPose::SharedPtr& goal_handle);
    void result_callback(
        const GoalHandleNavigateToPose::WrappedResult& result);
    void feedback_callback(
        GoalHandleNavigateToPose::SharedPtr,
        const std::shared_ptr<const NavigateToPose::Feedback> feedback);

    // FollowPath callbacks
    void follow_path_goal_response_callback(
        const GoalHandleFollowPath::SharedPtr& goal_handle);
    void follow_path_result_callback(
        const GoalHandleFollowPath::WrappedResult& result);
    void follow_path_feedback_callback(
        GoalHandleFollowPath::SharedPtr,
        const std::shared_ptr<const FollowPath::Feedback> feedback);

    std::shared_ptr<rclcpp::Node> node_;
    std::string robot_name_;
    std::string fleet_name_;

    // TF listener for pose
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Nav2 Action clients
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_action_client_;
    rclcpp_action::Client<FollowPath>::SharedPtr follow_path_client_;

    // Path execution state
    std::mutex path_mutex_;
    std::vector<rmf_fleet_msgs::msg::Location> current_path_;
    size_t current_path_index_ = 0;
    std::string current_task_id_;
    std::atomic<bool> executing_path_{false};
    std::atomic<bool> nav_goal_active_{false};
    std::atomic<bool> nav_goal_succeeded_{false};
    std::atomic<bool> nav_goal_aborted_{false};
    std::atomic<bool> follow_path_goal_active_{false};
    GoalHandleFollowPath::SharedPtr follow_path_goal_handle_;

    // Current robot pose (updated from TF)
    std::mutex pose_mutex_;
    double robot_x_ = 0.0;
    double robot_y_ = 0.0;
    double robot_yaw_ = 0.0;
    std::atomic<bool> pose_received_{false};

    // Battery — updated from /lowstate BMS
    std::atomic<double> battery_percent_{100.0};
    std::atomic<bool> battery_data_received_{false};
    std::atomic<float> power_v_{0.0f};
    std::atomic<float> power_a_{0.0f};
    std::atomic<uint8_t> bms_status_{0};
    std::atomic<int32_t> bms_current_{0};
    std::atomic<bool> battery_info_logged_{false};

    // /lowstate subscriber for battery
    rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr lowstate_sub_;

    // Timer for pose updates
    rclcpp::TimerBase::SharedPtr pose_timer_;
};

} // namespace unitree_manager
