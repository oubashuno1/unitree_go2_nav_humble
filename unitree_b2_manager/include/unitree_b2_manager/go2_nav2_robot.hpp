#pragma once

#include "robot_interface.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <mutex>
#include <atomic>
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
    // Nav2 Action client
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    void send_next_waypoint();
    void cancel_current_goal();
    bool get_robot_pose(double& x, double& y, double& yaw);

    // Action callbacks
    void goal_response_callback(
        const GoalHandleNavigateToPose::SharedPtr& goal_handle);
    void result_callback(
        const GoalHandleNavigateToPose::WrappedResult& result);
    void feedback_callback(
        GoalHandleNavigateToPose::SharedPtr,
        const std::shared_ptr<const NavigateToPose::Feedback> feedback);

    std::shared_ptr<rclcpp::Node> node_;
    std::string robot_name_;
    std::string fleet_name_;

    // TF listener for pose
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Nav2 Action client
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_action_client_;

    // Path execution state
    std::mutex path_mutex_;
    std::vector<rmf_fleet_msgs::msg::Location> current_path_;
    size_t current_path_index_ = 0;
    std::string current_task_id_;
    std::atomic<bool> executing_path_{false};
    std::atomic<bool> nav_goal_active_{false};
    std::atomic<bool> nav_goal_succeeded_{false};
    std::atomic<bool> nav_goal_aborted_{false};

    // Current robot pose (updated from TF)
    std::mutex pose_mutex_;
    double robot_x_ = 0.0;
    double robot_y_ = 0.0;
    double robot_yaw_ = 0.0;
    std::atomic<bool> pose_received_{false};

    // Battery (placeholder — can be fed from Unitree SDK or a /battery topic)
    std::atomic<double> battery_percent_{100.0};

    // Timer for pose updates
    rclcpp::TimerBase::SharedPtr pose_timer_;
};

} // namespace unitree_manager
