#include "unitree_b2_manager/c2_robot.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <geometry_msgs/msg/quaternion.hpp>
#include <chrono>
#include <cmath>

using namespace std::chrono_literals;

namespace unitree_manager {

static void euler_from_quaternion(const geometry_msgs::msg::Quaternion& q, double& roll, double& pitch, double& yaw) {
    tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);
    tf2::Matrix3x3 m(tf_q);
    m.getRPY(roll, pitch, yaw);
}

static geometry_msgs::msg::Quaternion quaternion_from_euler(double roll, double pitch, double yaw) {
    tf2::Quaternion q;
    q.setRPY(roll, pitch, yaw);
    geometry_msgs::msg::Quaternion msg;
    msg.x = q.x();
    msg.y = q.y();
    msg.z = q.z();
    msg.w = q.w();
    return msg;
}

C2Robot::C2Robot(std::shared_ptr<rclcpp::Node> rmf_node,
                 const std::string& robot_name,
                 const std::string& fleet_name,
                 int robot_domain_id,
                 const std::string& cmd_vel_topic,
                 const std::string& pose_topic,
                 const std::string& battery_topic)
    : rmf_node_(rmf_node),
      robot_name_(robot_name),
      fleet_name_(fleet_name),
      robot_domain_id_(robot_domain_id)
{
    // Create a new context for the robot communication (to isolate domain IDs)
    rclcpp::InitOptions init_options;
    init_options.set_domain_id(robot_domain_id_);
    
    robot_context_ = std::make_shared<rclcpp::Context>();
    robot_context_->init(0, nullptr, init_options);
    
    rclcpp::NodeOptions node_options;
    node_options.context(robot_context_);
    // In newer ROS 2 versions (Jazzy/Rolling), .namespace_() was deprecated or changed.
    // We can just pass the namespace to the Node constructor directly.
    
    robot_node_ = std::make_shared<rclcpp::Node>("c2_client_" + std::to_string(robot_domain_id_), "", node_options);

    
    cmd_vel_pub_ = robot_node_->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    
    // We no longer need the fallback check since we pass "/amcl_pose" directly, 
    // but we'll use 'pose_topic' variable directly now.
    amcl_pose_sub_ = robot_node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        pose_topic, 10, std::bind(&C2Robot::amcl_pose_cb, this, std::placeholders::_1));
        
    battery_sub_ = robot_node_->create_subscription<std_msgs::msg::Float32>(
        battery_topic, 10, std::bind(&C2Robot::battery_cb, this, std::placeholders::_1));

    follow_path_client_ = rclcpp_action::create_client<nav2_msgs::action::FollowPath>(
        robot_node_, "/follow_path");

    pick_red_client_ = robot_node_->create_client<std_srvs::srv::Trigger>("/arm/pick_red");
    place_red_client_ = robot_node_->create_client<std_srvs::srv::Trigger>("/arm/place_red");
    
    last_msg_time_ = rmf_node_->now();
    
    RCLCPP_INFO(rmf_node_->get_logger(), "C2Robot created on Domain ID: %d", robot_domain_id_);
}

C2Robot::~C2Robot() {
    stop();
    spinning_ = false;
    if (robot_context_->is_valid()) {
        robot_context_->shutdown("Destructor called");
    }
    if (spin_thread_.joinable()) {
        spin_thread_.join();
    }
}

void C2Robot::init() {
    spinning_ = true;
    spin_thread_ = std::thread([this]() {
        rclcpp::spin(robot_node_);
    });
    RCLCPP_INFO(rmf_node_->get_logger(), "C2Robot initialized and spinning in background.");
}

void C2Robot::amcl_pose_cb(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    x_ = msg->pose.pose.position.x;
    y_ = msg->pose.pose.position.y;
    double r, p;
    euler_from_quaternion(msg->pose.pose.orientation, r, p, yaw_);
    
    last_msg_time_ = rmf_node_->now();
    if (!is_connected_) {
        RCLCPP_INFO(rmf_node_->get_logger(), "Robot Odometry received. Connected!");
        is_connected_ = true;
    }
}

void C2Robot::battery_cb(const std_msgs::msg::Float32::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    double voltage = msg->data;
    if (voltage >= v_max_) battery_soc_ = 100.0;
    else if (voltage <= v_min_) battery_soc_ = 0.0;
    else battery_soc_ = (voltage - v_min_) / (v_max_ - v_min_) * 100.0;
    
    last_msg_time_ = rmf_node_->now();
    is_connected_ = true;
}

bool C2Robot::is_connected() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (is_connected_) {
        auto now = rmf_node_->now();
        if ((now - last_msg_time_).seconds() > 5.0) {
            RCLCPP_WARN(rmf_node_->get_logger(), "C2Robot disconnected! Timeout.");
            is_connected_ = false;
        }
    }
    return is_connected_;
}

void C2Robot::execute_path(const std::vector<rmf_fleet_msgs::msg::Location>& path, const std::string& task_id) {
    if (path.empty()) return;
    
    // [Anti-In-Place-Navigation Logic]
    // RMF often sends a 1-waypoint path request when it wants the robot to stay in place or align.
    // Nav2's FollowPath can fail (Code 6) if the distance to the goal is virtually 0.
    // So if the path is extremely short, we don't even bother calling Nav2.
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    if (path.size() == 1) {
        double dist = std::hypot(path.back().x - x_, path.back().y - y_);
        if (dist < 0.1) {
            RCLCPP_INFO(rmf_node_->get_logger(), "[%s] Received 1-waypoint in-place path (dist: %.2f m). Skipping Nav2 to prevent Code 6.", task_id.c_str(), dist);
            // Simulate success
            current_task_id_ = task_id;
            current_path_.clear();
            current_path_index_ = 0;
            nav_goal_active_ = false;
            current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
            return;
        }
    } else if (path.size() > 1) {
        // Also skip Nav2 if the final destination is very close, to prevent short-path aborts
        double dist_to_goal = std::hypot(path.back().x - x_, path.back().y - y_);
        if (dist_to_goal < 0.2) {
            RCLCPP_INFO(rmf_node_->get_logger(), "[%s] Robot is already at the final destination (dist: %.2f m). Skipping Nav2 to prevent Code 6.", task_id.c_str(), dist_to_goal);
            current_task_id_ = task_id;
            current_path_.clear();
            current_path_index_ = 0;
            nav_goal_active_ = false;
            current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
            return;
        }
    }

    if (nav_goal_active_ && current_goal_handle_) {
        RCLCPP_INFO(rmf_node_->get_logger(), "Canceling previous Nav2 Goal...");
        follow_path_client_->async_cancel_goal(current_goal_handle_);
        // IMPORTANT: We must wait a tiny bit or let the previous goal actually cancel,
        // but since it's async, we just clear the handle and proceed.
        current_goal_handle_ = nullptr;
    }

    current_task_id_ = task_id;
    current_path_ = path;
    current_path_index_ = 0; // Reset index
    nav_goal_active_ = true;
    current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_MOVING;
    goal_start_time_ = rmf_node_->now(); // 记录任务开始时间

    if (!follow_path_client_->wait_for_action_server(std::chrono::seconds(2))) {
        RCLCPP_ERROR(rmf_node_->get_logger(), "Nav2 FollowPath action server not available!");
        nav_goal_active_ = false;
        current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_ADAPTER_ERROR; // MODE_ADAPTER_ERROR
        return;
    }

    nav_msgs::msg::Path path_msg;
    path_msg.header.frame_id = "map";
    //path_msg.header.stamp = rmf_node_->now();
    path_msg.header.stamp.sec = 0;
    path_msg.header.stamp.nanosec = 0;

    // Interpolation Logic from Python code
    // IMPORTANT: Unitree Nav2's FollowPath might be expecting a coarse path (just waypoints)
    // rather than a densely interpolated path. If we interpolate too densely (e.g. 0.1m), 
    // the local planner might fail to follow it smoothly and abort (Code 6).
    // Let's try skipping interpolation and just passing the raw RMF waypoints,
    // since Nav2's FollowPath is perfectly capable of handling sparse waypoints.
    
    std::vector<std::tuple<double, double, double>> poses_to_send;
    
    // Uncomment this to re-enable 0.1m interpolation if strictly required by the controller
    /*
    double step_size = 0.1;
    for (size_t i = 0; i < path.size(); ++i) {
        if (i == 0) {
            poses_to_send.push_back({path[i].x, path[i].y, path[i].yaw});
            continue;
        }
        auto p1 = path[i-1];
        auto p2 = path[i];
        double dx = p2.x - p1.x;
        double dy = p2.y - p1.y;
        double dist = std::hypot(dx, dy);
        double segment_yaw = std::atan2(dy, dx);

        if (dist > step_size) {
            int num_steps = static_cast<int>(dist / step_size);
            for (int j = 1; j < num_steps; ++j) {
                double t = static_cast<double>(j) / num_steps;
                double ix = p1.x + t * dx;
                double iy = p1.y + t * dy;
                poses_to_send.push_back({ix, iy, segment_yaw});
            }
            poses_to_send.push_back({p2.x, p2.y, p2.yaw});
        } else {
            poses_to_send.push_back({p2.x, p2.y, p2.yaw});
        }
    }
    */
    
    // Use raw RMF waypoints instead of dense interpolation
    for (const auto& wp : path) {
        poses_to_send.push_back({wp.x, wp.y, wp.yaw});
    }

    for (const auto& p : poses_to_send) {
        geometry_msgs::msg::PoseStamped pose;
        //pose.header = path_msg.header;
        pose.header.frame_id = "map";
        pose.header.stamp.sec = 0;
        pose.header.stamp.nanosec = 0;
        
        // 坐标转换：将 RMF 世界坐标 (可能包含 scale / translation) 转换为 Nav2 的局部坐标 (map)
        // 目前假设传入的 path 已经是基于 map_scale 和 map_translation 修正过的坐标，或者不需要修正。
        // （RMF Fleet Adapter 默认会在下发 PathRequest 之前应用坐标逆变换，如果 building.yaml 中设置了 translation）。
        
        pose.pose.position.x = std::get<0>(p);
        pose.pose.position.y = std::get<1>(p);
        pose.pose.orientation = quaternion_from_euler(0.0, 0.0, std::get<2>(p));
        path_msg.poses.push_back(pose);
    }
    
    // Debug print the first and last point to verify coordinates
    if (!path_msg.poses.empty()) {
        RCLCPP_INFO(rmf_node_->get_logger(), "Path start: (%.2f, %.2f), Path end: (%.2f, %.2f)",
            path_msg.poses.front().pose.position.x, path_msg.poses.front().pose.position.y,
            path_msg.poses.back().pose.position.x, path_msg.poses.back().pose.position.y);
    }

    auto goal_msg = nav2_msgs::action::FollowPath::Goal();
    goal_msg.path = path_msg;
    // For unitree Nav2, we shouldn't hardcode controller_id if not needed, 
    // but some systems strictly require empty string instead of uninitialized, or specific ones.
    // Let's leave them unassigned so Nav2 uses the default.
    // Update: wait, FollowPath action DOES require these to be populated in many nav2 distros.
    // Let's set them to empty string so it uses whatever the default is.
    goal_msg.controller_id = "";
    goal_msg.goal_checker_id = "";

    RCLCPP_INFO(rmf_node_->get_logger(), "Sending FollowPath goal to C2 with %zu points", path_msg.poses.size());

    auto send_goal_options = rclcpp_action::Client<nav2_msgs::action::FollowPath>::SendGoalOptions();
    send_goal_options.goal_response_callback =
        std::bind(&C2Robot::goal_response_callback, this, std::placeholders::_1);
    send_goal_options.result_callback =
        std::bind(&C2Robot::get_result_callback, this, std::placeholders::_1);
    
    RCLCPP_INFO(rmf_node_->get_logger(), "Sending FollowPath goal...");
    
    // DO NOT clear current_goal_handle_ here. It gets set in goal_response_callback.
    // If we call async_send_goal multiple times quickly, we need to ensure the previous goal was canceled.
    
    follow_path_client_->async_send_goal(goal_msg, send_goal_options);
}

void C2Robot::goal_response_callback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::FollowPath>::SharedPtr& goal_handle) {
    if (!goal_handle) {
        RCLCPP_ERROR(rmf_node_->get_logger(), "Nav2 Goal was rejected by C2 server");
        std::lock_guard<std::mutex> lock(state_mutex_);
        nav_goal_active_ = false;
        current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_ADAPTER_ERROR; // MODE_ADAPTER_ERROR
    } else {
        RCLCPP_INFO(rmf_node_->get_logger(), "Nav2 Goal accepted by C2, navigating...");
        std::lock_guard<std::mutex> lock(state_mutex_);
        current_goal_handle_ = goal_handle;
    }
}

void C2Robot::get_result_callback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::FollowPath>::WrappedResult& result) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    // Log the result code to understand what is happening
    RCLCPP_INFO(rmf_node_->get_logger(), "[%s] C2Robot::get_result_callback triggered with code: %d", current_task_id_.c_str(), static_cast<int>(result.code));
    
    // Only update state if this result belongs to our CURRENT goal.
    // If current_goal_handle_ is different or null, it means we already cancelled this one 
    // and started a new one, so we shouldn't overwrite the state.
    if (!current_goal_handle_) {
        RCLCPP_INFO(rmf_node_->get_logger(), "Ignoring Nav2 result because current_goal_handle_ is null (goal was cancelled).");
        return;
    }
    
    if (result.goal_id != current_goal_handle_->get_goal_id()) {
        RCLCPP_INFO(rmf_node_->get_logger(), "Ignoring Nav2 result because it belongs to an old/cancelled goal.");
        return;
    }
    
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_INFO(rmf_node_->get_logger(), "[%s] C2 Nav2 Path completed successfully!", current_task_id_.c_str());
        
        // Before clearing the path, let's make sure the robot actually reached the END of the path requested by RMF
        // If the path was only partially executed (e.g. Nav2 succeeded but on a truncated path), RMF shouldn't think we are at the final destination
        
        current_path_.clear();
        current_path_index_ = 0;
        nav_goal_active_ = false;
        current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
        current_goal_handle_ = nullptr;
    } else {
        RCLCPP_WARN(rmf_node_->get_logger(), "[%s] C2 Nav2 Path failed or was canceled (Code: %d). Requesting replan.", current_task_id_.c_str(), static_cast<int>(result.code));
        
        // IMPORTANT: If Nav2 fails or is aborted (Code 6), we MUST clear the path and set the mode to IDLE.
        // If we leave the path populated, RMF will think the robot is still executing the old path and will NEVER
        // send a new path request, causing the entire fleet adapter to deadlock on this robot.
        current_path_.clear();
        current_path_index_ = 0;
        nav_goal_active_ = false;
        current_goal_handle_ = nullptr;
        
        // Setting to IDLE instead of ADAPTER_ERROR so RMF can immediately replan and send a new path.
        current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
    }
}

void C2Robot::stop() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (nav_goal_active_ && current_goal_handle_) {
        follow_path_client_->async_cancel_goal(current_goal_handle_);
        current_goal_handle_ = nullptr;
    }
    
    auto stop_msg = geometry_msgs::msg::Twist();
    stop_msg.linear.x = 0.0;
    stop_msg.angular.z = 0.0;
    cmd_vel_pub_->publish(stop_msg);

    current_path_.clear();
    current_path_index_ = 0;
    nav_goal_active_ = false;
    current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
}

void C2Robot::move(double vx, double vy, double vyaw) {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vx;
    msg.linear.y = vy;
    msg.linear.z = 0.0;
    msg.angular.x = 0.0;
    msg.angular.y = 0.0;
    msg.angular.z = vyaw;
    cmd_vel_pub_->publish(msg);
}

void C2Robot::move_to_pos(double x, double y, double yaw) {
    rmf_fleet_msgs::msg::Location loc;
    loc.x = x;
    loc.y = y;
    loc.yaw = yaw;
    std::vector<rmf_fleet_msgs::msg::Location> single_path = {loc};
    execute_path(single_path, "teleop_move_to_pos");
}

void C2Robot::execute_action(const std::string& action, const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) {
    // Calling the new async method but with a dummy callback since this method doesn't support returning results
    execute_action_with_callback(action, params, [](bool, const std::string&){});
}

void C2Robot::execute_action_with_callback(
    const std::string& action, 
    const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params,
    std::function<void(bool, const std::string&)> callback) 
{
    (void)params;
    
    // Original C2 actions mapped to robot
    if (action == "pick_red") {
        if (!pick_red_client_->wait_for_service(std::chrono::seconds(2))) {
            RCLCPP_ERROR(rmf_node_->get_logger(), "C2Robot: Service /arm/pick_red not available!");
            if (callback) callback(false, "Service /arm/pick_red not available");
            return;
        }
        
        std::lock_guard<std::mutex> svc_lock(service_mutex_);
        if (is_pick_service_active_) {
            RCLCPP_WARN(rmf_node_->get_logger(), "C2Robot: /arm/pick_red is ALREADY active. Dropping request at the service level.");
            return; // 强行阻断并发的底层调用
        }
        is_pick_service_active_ = true;

        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
        RCLCPP_INFO(rmf_node_->get_logger(), "C2Robot: Calling /arm/pick_red service...");
        
        auto result_future = pick_red_client_->async_send_request(req);
        
        // Create a shared_future to safely pass into the detached thread
        std::shared_future<std::shared_ptr<std_srvs::srv::Trigger::Response>> shared_future = result_future.future.share();
        
        // Use a detached thread to wait for the result with timeout
        std::thread([this, shared_future, callback]() {
            auto status = shared_future.wait_for(std::chrono::seconds(25)); // 增加到 25 秒
            
            std::lock_guard<std::mutex> svc_lock(this->service_mutex_);
            this->is_pick_service_active_ = false; // 解锁
            
            if (status == std::future_status::ready) {
                try {
                    auto response = shared_future.get();
                    RCLCPP_INFO(this->rmf_node_->get_logger(), "C2Robot: /arm/pick_red completed. Success: %s, Message: %s",
                                response->success ? "true" : "false", response->message.c_str());
                    if (callback) callback(response->success, response->message);
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(this->rmf_node_->get_logger(), "C2Robot: Service call failed: %s", e.what());
                    if (callback) callback(false, std::string("Exception: ") + e.what());
                }
            } else {
                RCLCPP_ERROR(this->rmf_node_->get_logger(), "C2Robot: Service /arm/pick_red TIMED OUT after 25 seconds!");
                if (callback) callback(false, "Service call timed out");
            }
        }).detach();
    } else if (action == "place_red") {
        if (!place_red_client_->wait_for_service(std::chrono::seconds(2))) {
            RCLCPP_ERROR(rmf_node_->get_logger(), "C2Robot: Service /arm/place_red not available!");
            if (callback) callback(false, "Service /arm/place_red not available");
            return;
        }

        std::lock_guard<std::mutex> svc_lock(service_mutex_);
        if (is_place_service_active_) {
            RCLCPP_WARN(rmf_node_->get_logger(), "C2Robot: /arm/place_red is ALREADY active. Dropping request at the service level.");
            return;
        }
        is_place_service_active_ = true;

        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
        RCLCPP_INFO(rmf_node_->get_logger(), "C2Robot: Calling /arm/place_red service...");
        
        auto result_future = place_red_client_->async_send_request(req);
        
        std::shared_future<std::shared_ptr<std_srvs::srv::Trigger::Response>> shared_future = result_future.future.share();
        
        std::thread([this, shared_future, callback]() {
            auto status = shared_future.wait_for(std::chrono::seconds(25));
            
            std::lock_guard<std::mutex> svc_lock(this->service_mutex_);
            this->is_place_service_active_ = false;
            
            if (status == std::future_status::ready) {
                try {
                    auto response = shared_future.get();
                    RCLCPP_INFO(this->rmf_node_->get_logger(), "C2Robot: /arm/place_red completed. Success: %s, Message: %s",
                                response->success ? "true" : "false", response->message.c_str());
                    if (callback) callback(response->success, response->message);
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(this->rmf_node_->get_logger(), "C2Robot: Service call failed: %s", e.what());
                    if (callback) callback(false, std::string("Exception: ") + e.what());
                }
            } else {
                RCLCPP_ERROR(this->rmf_node_->get_logger(), "C2Robot: Service /arm/place_red TIMED OUT after 25 seconds!");
                if (callback) callback(false, "Service call timed out");
            }
        }).detach();
    } else {
        RCLCPP_WARN(rmf_node_->get_logger(), "C2Robot: Unknown action '%s'", action.c_str());
        if (callback) callback(false, "Unknown action");
    }
}

void C2Robot::populate_state(rmf_fleet_msgs::msg::RobotState& state) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    state.battery_percent = battery_soc_;
    state.location.x = x_;
    state.location.y = y_;
    state.location.yaw = yaw_;
    
    // Path progression estimation
    if (nav_goal_active_ && !current_path_.empty() && current_path_index_ < current_path_.size()) {
        // Timeout protection logic: if the goal is active for too long, cancel it.
        // Assuming a maximum reasonable travel time. For now, let's use 120 seconds.
        // You can adjust this timeout based on your map size.
        double elapsed_time = (rmf_node_->now() - goal_start_time_).seconds();
        if (elapsed_time > 120.0) {
            RCLCPP_WARN(rmf_node_->get_logger(), "Nav2 Goal timeout (%.1f s) exceeded. Force canceling.", elapsed_time);
            if (current_goal_handle_) {
                follow_path_client_->async_cancel_goal(current_goal_handle_);
                current_goal_handle_ = nullptr;
            }
            nav_goal_active_ = false;
            current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE; // Let RMF replan
            current_path_.clear();
            current_path_index_ = 0;
        }
        
        // Debug
        // RCLCPP_INFO(rmf_node_->get_logger(), "Path progression: %zu / %zu", current_path_index_, current_path_.size());
        
        size_t search_limit = std::min(current_path_index_ + 10, current_path_.size());
        double min_dist = std::numeric_limits<double>::max();
        size_t closest_idx = current_path_index_;
        
        for (size_t i = current_path_index_; i < search_limit; ++i) {
            double dx = current_path_[i].x - x_;
            double dy = current_path_[i].y - y_;
            double dist = std::hypot(dx, dy);
            if (dist < min_dist) {
                min_dist = dist;
                closest_idx = i;
            }
        }
        
        if (closest_idx > current_path_index_) {
            current_path_index_ = closest_idx;
        }
        
        // If we are extremely close to the final destination, we can forcefully consider it done
        // in case Nav2 is stuck and not sending the SUCCEEDED result.
        /*
        if (current_path_index_ >= current_path_.size() - 2) {
            double dist_to_goal = std::hypot(current_path_.back().x - x_, current_path_.back().y - y_);
            if (dist_to_goal < 0.3) {
                // We are within 30cm of the final goal.
                if (nav_goal_active_ && current_goal_handle_) {
                    follow_path_client_->async_cancel_goal(current_goal_handle_);
                    current_goal_handle_ = nullptr;
                }
                nav_goal_active_ = false;
                current_mode_ = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
                current_path_.clear();
                current_path_index_ = 0;
                RCLCPP_INFO(rmf_node_->get_logger(), "Forcefully completed path because robot is within 0.3m of goal.");
            }
        }
        */
    }
    
    if (!current_path_.empty() && current_path_index_ < current_path_.size()) {
        state.path.assign(current_path_.begin() + current_path_index_, current_path_.end());
    }
    
    state.mode.mode = current_mode_;
    state.task_id = current_task_id_;
}

double C2Robot::get_battery() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return battery_soc_;
}

void C2Robot::charge() {
    RCLCPP_INFO(rmf_node_->get_logger(), "C2Robot: Received charge command, but C2 has no native charge command. Ignoring.");
}

} // namespace unitree_manager
