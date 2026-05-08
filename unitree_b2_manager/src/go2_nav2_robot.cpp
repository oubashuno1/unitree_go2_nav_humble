#include "unitree_b2_manager/go2_nav2_robot.hpp"

#include <cmath>
#include <chrono>

namespace unitree_manager {

Go2Nav2Robot::Go2Nav2Robot(std::shared_ptr<rclcpp::Node> node,
                           const std::string& robot_name,
                           const std::string& fleet_name)
    : node_(node),
      robot_name_(robot_name),
      fleet_name_(fleet_name)
{
}

Go2Nav2Robot::~Go2Nav2Robot() {
    cancel_current_goal();
}

void Go2Nav2Robot::init() {
    // TF buffer and listener for robot pose (map → base_link)
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Nav2 NavigateToPose action client
    nav_action_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");

    RCLCPP_INFO(node_->get_logger(),
        "Go2Nav2Robot initialized. Waiting for Nav2 action server on 'navigate_to_pose'...");

    // Timer to periodically update robot pose from TF
    pose_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(100),
        [this]() {
            double x, y, yaw;
            if (get_robot_pose(x, y, yaw)) {
                std::lock_guard<std::mutex> lock(pose_mutex_);
                robot_x_ = x;
                robot_y_ = y;
                robot_yaw_ = yaw;
                pose_received_ = true;
            }
        });
}

bool Go2Nav2Robot::get_robot_pose(double& x, double& y, double& yaw) {
    try {
        auto transform = tf_buffer_->lookupTransform(
            "map", "base_link", tf2::TimePointZero,
            std::chrono::milliseconds(200));

        x = transform.transform.translation.x;
        y = transform.transform.translation.y;

        // Extract yaw from quaternion
        double qz = transform.transform.rotation.z;
        double qw = transform.transform.rotation.w;
        yaw = 2.0 * std::atan2(qz, qw);
        // Normalize to [-pi, pi]
        while (yaw > M_PI) yaw -= 2.0 * M_PI;
        while (yaw < -M_PI) yaw += 2.0 * M_PI;

        return true;
    } catch (const tf2::TransformException& ex) {
        RCLCPP_DEBUG(node_->get_logger(), "TF lookup failed: %s", ex.what());
        return false;
    }
}

void Go2Nav2Robot::execute_path(
    const std::vector<rmf_fleet_msgs::msg::Location>& path,
    const std::string& task_id)
{
    std::lock_guard<std::mutex> lock(path_mutex_);

    if (path.empty()) {
        RCLCPP_WARN(node_->get_logger(), "Go2Nav2Robot: Empty path received for task %s", task_id.c_str());
        return;
    }

    current_path_ = path;
    current_path_index_ = 0;
    current_task_id_ = task_id;
    executing_path_ = true;
    nav_goal_active_ = false;
    nav_goal_succeeded_ = false;
    nav_goal_aborted_ = false;

    RCLCPP_INFO(node_->get_logger(),
        "Go2Nav2Robot: Starting path execution for task '%s' with %zu waypoints",
        task_id.c_str(), path.size());

    // Send the first waypoint to Nav2
    // Must unlock before calling send_next_waypoint which may take time
    path_mutex_.unlock();
    send_next_waypoint();
    path_mutex_.lock();
}

void Go2Nav2Robot::send_next_waypoint() {
    std::lock_guard<std::mutex> lock(path_mutex_);

    if (!executing_path_ || current_path_index_ >= current_path_.size()) {
        return;
    }

    if (!nav_action_client_->wait_for_action_server(std::chrono::seconds(2))) {
        RCLCPP_ERROR(node_->get_logger(), "Nav2 action server 'navigate_to_pose' not available!");
        executing_path_ = false;
        return;
    }

    const auto& target = current_path_[current_path_index_];

    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.header.stamp = node_->now();
    goal_msg.pose.pose.position.x = target.x;
    goal_msg.pose.pose.position.y = target.y;
    goal_msg.pose.pose.position.z = 0.0;

    // Set orientation from yaw
    double half_yaw = target.yaw / 2.0;
    goal_msg.pose.pose.orientation.z = std::sin(half_yaw);
    goal_msg.pose.pose.orientation.w = std::cos(half_yaw);

    // Set the robot name in the goal for tracking
    goal_msg.behavior_tree = ""; // Use default BT

    auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_goal_options.goal_response_callback =
        std::bind(&Go2Nav2Robot::goal_response_callback, this, std::placeholders::_1);
    send_goal_options.result_callback =
        std::bind(&Go2Nav2Robot::result_callback, this, std::placeholders::_1);
    send_goal_options.feedback_callback =
        std::bind(&Go2Nav2Robot::feedback_callback, this,
            std::placeholders::_1, std::placeholders::_2);

    nav_goal_active_ = false;
    nav_goal_succeeded_ = false;
    nav_goal_aborted_ = false;

    RCLCPP_INFO(node_->get_logger(),
        "Go2Nav2Robot: Sending waypoint %zu/%zu to Nav2 (%.2f, %.2f, yaw=%.2f) task=%s",
        current_path_index_ + 1, current_path_.size(),
        target.x, target.y, target.yaw, current_task_id_.c_str());

    nav_action_client_->async_send_goal(goal_msg, send_goal_options);
}

void Go2Nav2Robot::goal_response_callback(
    const GoalHandleNavigateToPose::SharedPtr& goal_handle)
{
    if (!goal_handle) {
        RCLCPP_ERROR(node_->get_logger(), "Go2Nav2Robot: Nav2 goal was rejected by server");
        std::lock_guard<std::mutex> lock(path_mutex_);
        nav_goal_active_ = false;
        nav_goal_aborted_ = true;
        executing_path_ = false;
    } else {
        RCLCPP_INFO(node_->get_logger(), "Go2Nav2Robot: Nav2 goal accepted");
        nav_goal_active_ = true;
    }
}

void Go2Nav2Robot::result_callback(
    const GoalHandleNavigateToPose::WrappedResult& result)
{
    std::lock_guard<std::mutex> lock(path_mutex_);
    nav_goal_active_ = false;

    switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(node_->get_logger(),
                "Go2Nav2Robot: Waypoint %zu reached successfully", current_path_index_);
            nav_goal_succeeded_ = true;
            current_path_index_++;

            if (current_path_index_ >= current_path_.size()) {
                RCLCPP_INFO(node_->get_logger(),
                    "Go2Nav2Robot: All waypoints completed for task '%s'", current_task_id_.c_str());
                executing_path_ = false;
            } else {
                // Send next waypoint — unlock first since send_next_waypoint needs the lock
                path_mutex_.unlock();
                send_next_waypoint();
                path_mutex_.lock();
            }
            break;

        case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(node_->get_logger(),
                "Go2Nav2Robot: Nav2 goal aborted at waypoint %zu for task '%s'",
                current_path_index_, current_task_id_.c_str());
            nav_goal_aborted_ = true;
            executing_path_ = false;
            break;

        case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_INFO(node_->get_logger(), "Go2Nav2Robot: Nav2 goal was canceled");
            break;

        default:
            RCLCPP_WARN(node_->get_logger(), "Go2Nav2Robot: Nav2 goal ended with unknown result code");
            nav_goal_aborted_ = true;
            executing_path_ = false;
            break;
    }
}

void Go2Nav2Robot::feedback_callback(
    GoalHandleNavigateToPose::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback)
{
    // Navigation feedback — current pose and distance remaining
    RCLCPP_DEBUG(node_->get_logger(),
        "Go2Nav2Robot: Nav2 feedback — distance remaining: %.2f m",
        feedback->distance_remaining);
}

void Go2Nav2Robot::cancel_current_goal() {
    if (nav_goal_active_ && nav_action_client_) {
        RCLCPP_INFO(node_->get_logger(), "Go2Nav2Robot: Canceling current Nav2 goal");
        nav_action_client_->async_cancel_all_goals();
        nav_goal_active_ = false;
    }
}

void Go2Nav2Robot::stop() {
    RCLCPP_INFO(node_->get_logger(), "Go2Nav2Robot: Stop requested");
    std::lock_guard<std::mutex> lock(path_mutex_);
    executing_path_ = false;
    current_path_.clear();
    current_path_index_ = 0;
    path_mutex_.unlock();

    cancel_current_goal();
}

void Go2Nav2Robot::execute_action(
    const std::string& action,
    const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params)
{
    RCLCPP_INFO(node_->get_logger(), "Go2Nav2Robot: Action '%s' requested", action.c_str());

    if (action == "stop" || action == "damp") {
        stop();
    } else {
        RCLCPP_WARN(node_->get_logger(),
            "Go2Nav2Robot: Action '%s' not supported in Nav2 mode. "
            "Physical actions require the Unitree SDK high_level_ctrl process.", action.c_str());
    }
}

void Go2Nav2Robot::populate_state(rmf_fleet_msgs::msg::RobotState& state) {
    state.name = robot_name_;
    state.task_id = current_task_id_;
    state.battery_percent = get_battery();

    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        state.location.x = robot_x_;
        state.location.y = robot_y_;
        state.location.yaw = robot_yaw_;
    }
    state.location.t = node_->now();

    if (executing_path_) {
        std::lock_guard<std::mutex> lock(path_mutex_);
        // Report remaining waypoints as the path
        if (current_path_index_ < current_path_.size()) {
            state.path = std::vector<rmf_fleet_msgs::msg::Location>(
                current_path_.begin() + current_path_index_, current_path_.end());
        }
        state.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_MOVING;
    } else {
        state.path.clear();
        state.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
    }
}

bool Go2Nav2Robot::is_connected() {
    return pose_received_;
}

double Go2Nav2Robot::get_battery() {
    // TODO: Integrate with Unitree SDK battery reading or a /battery topic
    // For now return a static high value
    return battery_percent_.load();
}

void Go2Nav2Robot::charge() {
    RCLCPP_INFO(node_->get_logger(),
        "Go2Nav2Robot: Charge requested. Navigate to charger waypoint via Nav2.");
    // In Nav2 mode, charging means navigating to the charger location.
    // The caller (GatewayManager) should send a PathRequest to the charger
    // and then issue a charge command once arrived.
    // For now, this is a no-op since the path-to-charger is handled by GatewayManager.
}

} // namespace unitree_manager
