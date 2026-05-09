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

    // Declare and read navigation mode parameter
    node_->declare_parameter<std::string>("go2_nav2_navigation_mode", "navigate_to_pose");
    std::string mode_str = node_->get_parameter("go2_nav2_navigation_mode").as_string();
    if (mode_str == "follow_path") {
        nav_mode_ = NavMode::FOLLOW_PATH;
    } else if (mode_str == "navigate_to_pose") {
        nav_mode_ = NavMode::NAVIGATE_TO_POSE;
    } else {
        RCLCPP_WARN(node_->get_logger(),
            "Go2Nav2Robot: Invalid go2_nav2_navigation_mode '%s'. "
            "Allowed values: 'navigate_to_pose', 'follow_path'. Falling back to 'navigate_to_pose'.",
            mode_str.c_str());
        nav_mode_ = NavMode::NAVIGATE_TO_POSE;
    }

    RCLCPP_INFO(node_->get_logger(),
        "Go2Nav2Robot: Navigation mode = %s",
        (nav_mode_ == NavMode::FOLLOW_PATH) ? "follow_path" : "navigate_to_pose");

    // Nav2 NavigateToPose action client
    nav_action_client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");

    // Nav2 FollowPath action client
    follow_path_client_ = rclcpp_action::create_client<FollowPath>(node_, "follow_path");

    RCLCPP_INFO(node_->get_logger(),
        "Go2Nav2Robot initialized. Waiting for Nav2 action servers...");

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

    // Subscribe to /lowstate for real battery data from Unitree GO2
    lowstate_sub_ = node_->create_subscription<unitree_go::msg::LowState>(
        "/lowstate",
        rclcpp::SensorDataQoS(),
        [this](const unitree_go::msg::LowState::SharedPtr msg) {
            // BMS state of charge (percentage)
            uint8_t soc = msg->bms_state.soc;
            if (soc > 100) {
                soc = 100;
            }
            battery_percent_.store(static_cast<double>(soc));

            // Diagnostic fields
            power_v_.store(msg->power_v);
            power_a_.store(msg->power_a);
            bms_status_.store(msg->bms_state.status);
            bms_current_.store(msg->bms_state.current);
            battery_data_received_.store(true);

            // Log once on first battery data receipt
            if (!battery_info_logged_.exchange(true)) {
                RCLCPP_INFO(node_->get_logger(),
                    "Go2Nav2Robot: Battery data received from /lowstate — soc=%u%%, "
                    "power_v=%.2fV, power_a=%.2fA, bms_status=%u, bms_current=%d",
                    static_cast<unsigned>(soc),
                    msg->power_v, msg->power_a,
                    static_cast<unsigned>(msg->bms_state.status),
                    msg->bms_state.current);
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
    std::unique_lock<std::mutex> lock(path_mutex_);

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
        "Go2Nav2Robot: Starting path execution for task '%s' with %zu waypoints (mode=%s)",
        task_id.c_str(), path.size(),
        (nav_mode_ == NavMode::FOLLOW_PATH) ? "follow_path" : "navigate_to_pose");

    // Must unlock before calling send methods which may take time
    lock.unlock();
    if (nav_mode_ == NavMode::FOLLOW_PATH) {
        send_follow_path();
    } else {
        send_next_waypoint();
    }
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
    std::unique_lock<std::mutex> lock(path_mutex_);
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
                lock.unlock();
                send_next_waypoint();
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

// ==================== FollowPath support ====================

void Go2Nav2Robot::send_follow_path() {
    std::lock_guard<std::mutex> lock(path_mutex_);

    if (!executing_path_ || current_path_.empty()) {
        return;
    }

    if (!follow_path_client_->wait_for_action_server(std::chrono::seconds(2))) {
        RCLCPP_ERROR(node_->get_logger(),
            "Nav2 action server 'follow_path' not available!");
        executing_path_ = false;
        return;
    }

    // Convert RMF path to nav_msgs::msg::Path
    auto goal_msg = FollowPath::Goal();
    goal_msg.path.header.frame_id = "map";
    goal_msg.path.header.stamp = node_->now();

    for (const auto& loc : current_path_) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = goal_msg.path.header;
        pose.pose.position.x = loc.x;
        pose.pose.position.y = loc.y;
        pose.pose.position.z = 0.0;
        double half_yaw = loc.yaw / 2.0;
        pose.pose.orientation.z = std::sin(half_yaw);
        pose.pose.orientation.w = std::cos(half_yaw);
        goal_msg.path.poses.push_back(pose);
    }

    goal_msg.controller_id = "";  // Use default controller
    goal_msg.goal_checker_id = "";  // Use default goal checker

    auto send_goal_options = rclcpp_action::Client<FollowPath>::SendGoalOptions();
    send_goal_options.goal_response_callback =
        std::bind(&Go2Nav2Robot::follow_path_goal_response_callback, this, std::placeholders::_1);
    send_goal_options.result_callback =
        std::bind(&Go2Nav2Robot::follow_path_result_callback, this, std::placeholders::_1);
    send_goal_options.feedback_callback =
        std::bind(&Go2Nav2Robot::follow_path_feedback_callback, this,
            std::placeholders::_1, std::placeholders::_2);

    follow_path_goal_active_ = false;

    RCLCPP_INFO(node_->get_logger(),
        "Go2Nav2Robot: Sending FollowPath goal with %zu poses to Nav2 (task=%s)",
        goal_msg.path.poses.size(), current_task_id_.c_str());

    follow_path_client_->async_send_goal(goal_msg, send_goal_options);
}

void Go2Nav2Robot::follow_path_goal_response_callback(
    const GoalHandleFollowPath::SharedPtr& goal_handle)
{
    if (!goal_handle) {
        RCLCPP_ERROR(node_->get_logger(),
            "Go2Nav2Robot: FollowPath goal was rejected by server");
        std::lock_guard<std::mutex> lock(path_mutex_);
        follow_path_goal_active_ = false;
        nav_goal_aborted_ = true;
        executing_path_ = false;
    } else {
        RCLCPP_INFO(node_->get_logger(), "Go2Nav2Robot: FollowPath goal accepted");
        follow_path_goal_active_ = true;
        follow_path_goal_handle_ = goal_handle;
    }
}

void Go2Nav2Robot::follow_path_result_callback(
    const GoalHandleFollowPath::WrappedResult& result)
{
    std::lock_guard<std::mutex> lock(path_mutex_);
    follow_path_goal_active_ = false;
    follow_path_goal_handle_.reset();

    switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(node_->get_logger(),
                "Go2Nav2Robot: FollowPath completed successfully for task '%s'",
                current_task_id_.c_str());
            current_path_index_ = current_path_.size();  // Mark all done
            executing_path_ = false;
            break;

        case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(node_->get_logger(),
                "Go2Nav2Robot: FollowPath aborted for task '%s'",
                current_task_id_.c_str());
            nav_goal_aborted_ = true;
            executing_path_ = false;
            break;

        case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_INFO(node_->get_logger(),
                "Go2Nav2Robot: FollowPath was canceled");
            executing_path_ = false;
            break;

        default:
            RCLCPP_WARN(node_->get_logger(),
                "Go2Nav2Robot: FollowPath ended with unknown result code");
            nav_goal_aborted_ = true;
            executing_path_ = false;
            break;
    }
}

void Go2Nav2Robot::follow_path_feedback_callback(
    GoalHandleFollowPath::SharedPtr,
    const std::shared_ptr<const FollowPath::Feedback> feedback)
{
    RCLCPP_DEBUG(node_->get_logger(),
        "Go2Nav2Robot: FollowPath feedback — distance_to_goal: %.2f, speed: %.2f",
        feedback->distance_to_goal,
        feedback->speed);
}

// ==================== End FollowPath support ====================

void Go2Nav2Robot::cancel_current_goal() {
    if (nav_goal_active_ && nav_action_client_) {
        RCLCPP_INFO(node_->get_logger(), "Go2Nav2Robot: Canceling current NavigateToPose goal");
        nav_action_client_->async_cancel_all_goals();
        nav_goal_active_ = false;
    }
    if (follow_path_goal_active_ && follow_path_client_) {
        RCLCPP_INFO(node_->get_logger(), "Go2Nav2Robot: Canceling current FollowPath goal");
        follow_path_client_->async_cancel_all_goals();
        follow_path_goal_active_ = false;
        follow_path_goal_handle_.reset();
    }
}

void Go2Nav2Robot::stop() {
    RCLCPP_INFO(node_->get_logger(), "Go2Nav2Robot: Stop requested");

    {
        std::lock_guard<std::mutex> lock(path_mutex_);
        executing_path_ = false;
        current_path_.clear();
        current_path_index_ = 0;
    }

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
        if (nav_mode_ == NavMode::FOLLOW_PATH) {
            // FollowPath: report the full path while executing
            state.path = current_path_;
        } else {
            // NavigateToPose: report remaining waypoints
            if (current_path_index_ < current_path_.size()) {
                state.path = std::vector<rmf_fleet_msgs::msg::Location>(
                    current_path_.begin() + current_path_index_, current_path_.end());
            }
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
