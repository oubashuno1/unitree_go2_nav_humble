#include "unitree_b2_manager/b2_robot.hpp"
#include <cmath>

namespace unitree_manager {

B2Robot::B2Robot(std::shared_ptr<rclcpp::Node> node,
                 const std::string& robot_name,
                 const std::string& fleet_name,
                 const std::string& dds_config_file,
                 int domain_id,
                 const std::string& network_interface)
    : node_(node),
      robot_name_(robot_name),
      fleet_name_(fleet_name),
      dds_config_file_(dds_config_file),
      domain_id_(domain_id),
      network_interface_(network_interface)
{
}

B2Robot::~B2Robot() {
    stop();
}

void B2Robot::init() {
    if (!dds_config_file_.empty()) {
        unitree::robot::ChannelFactory::Instance()->Init(dds_config_file_);
        RCLCPP_INFO(node_->get_logger(), "Connecting via CycloneDDS config: %s", dds_config_file_.c_str());
    } else {
        try {
            unitree::robot::ChannelFactory::Instance()->Init(domain_id_, network_interface_);
            RCLCPP_INFO(node_->get_logger(), "Connecting to robot on Domain ID: %d, Interface: %s", domain_id_, network_interface_.c_str());
        } catch (const std::exception& e) {
            unitree::robot::ChannelFactory::Instance()->Init(domain_id_, "");
            RCLCPP_WARN(node_->get_logger(), "DDS init failed on iface=%s (%s). Fallback to autodetermine", network_interface_.c_str(), e.what());
        }
    }

    sport_client_ = std::make_shared<unitree::robot::b2::SportClient>(false);
    sport_client_->SetTimeout(3.0f);

    state_sub_.reset(new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>("rt/sportmodestate"));
    state_sub_->InitChannel(std::bind(&B2Robot::HighStateHandler, this, std::placeholders::_1), 1);
    RCLCPP_INFO(node_->get_logger(), "Subscribed SportState topic=rt/sportmodestate");

    low_state_sub_.reset(new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::LowState_>("rt/lowstate"));
    low_state_sub_->InitChannel(std::bind(&B2Robot::LowStateHandler, this, std::placeholders::_1), 1);
    RCLCPP_INFO(node_->get_logger(), "Subscribed LowState topic=rt/lowstate");
}

void B2Robot::EnsureSportClientInit() {
    if (!client_initialized_) {
         try {
             sport_client_->Init();
             client_initialized_ = true;
             RCLCPP_INFO(node_->get_logger(), "SportClient initialized.");
         } catch (const std::exception& e) {
             RCLCPP_WARN(node_->get_logger(), "SportClient Init failed (Robot/Mock not reachable?): %s", e.what());
         }
    }
}

void B2Robot::HighStateHandler(const void* message) {
    current_sport_state_ = *(unitree_go::msg::dds_::SportModeState_ *)message;
    state_received_ = true;
}

void B2Robot::LowStateHandler(const void* message) {
    current_low_state_ = *(unitree_go::msg::dds_::LowState_ *)message;
    low_state_received_ = true;
}

bool B2Robot::is_connected() {
    return state_received_;
}

void B2Robot::execute_path_batch(std::vector<unitree::robot::b2::PathPoint> path) {
    size_t total = path.size();
    size_t batch_size = 30; 
    size_t step_size = 15;  
    
    if (total < 2) return; 

    size_t i = 0;
    while (i < total) {
        if (stop_path_thread_) {
            RCLCPP_INFO(node_->get_logger(), "Path execution stopped by signal.");
            return;
        }

        size_t start_idx = i;
        size_t end_idx = start_idx + batch_size;

        if (end_idx > total) {
            if (total >= batch_size) {
                start_idx = total - batch_size;
                end_idx = total;
            } else {
                start_idx = 0;
                end_idx = total;
            }
        }

        std::vector<unitree::robot::b2::PathPoint> chunk;
        chunk.reserve(end_idx - start_idx);
        
        float time_base = path[start_idx].timeFromStart;

        for (size_t k = start_idx; k < end_idx; ++k) {
            auto pt = path[k];
            pt.timeFromStart -= time_base; 
            chunk.push_back(pt);
        }
        
        int res = sport_client_->TrajectoryFollow(chunk);
        if (res != 0) {
             RCLCPP_ERROR(node_->get_logger(), "Batch TrajectoryFollow failed: %d", res);
             return; 
        }
        
        if (end_idx == total) {
            float full_duration = chunk.back().timeFromStart;
            float elapsed_in_batch = 0.0f;
            if (i > start_idx) {
                elapsed_in_batch = path[i].timeFromStart - path[start_idx].timeFromStart;
            }
            
            float remaining_wait = full_duration - elapsed_in_batch;
            if (remaining_wait < 0) remaining_wait = 0;

            std::unique_lock<std::mutex> lk(cv_mutex_);
            auto dur = std::chrono::duration<float>(remaining_wait);
            if (cv_path_thread_.wait_for(lk, dur, [this]{ return stop_path_thread_.load(); })) {
                 return; 
            }
            break; 
        }
        else {
            float wait_time = 0.0f;
            size_t next_i = i + step_size;
            if (next_i >= total) next_i = total - 1; 
            
            wait_time = path[next_i].timeFromStart - path[i].timeFromStart;
            
            std::unique_lock<std::mutex> lk(cv_mutex_);
            auto dur = std::chrono::duration<float>(wait_time);
            if (cv_path_thread_.wait_for(lk, dur, [this]{ return stop_path_thread_.load(); })) {
                 return; 
            }
            
            i = next_i;
        }
    }
    
    executing_path_ = false;
    RCLCPP_INFO(node_->get_logger(), "Full path execution completed.");
}

void B2Robot::execute_path(const std::vector<rmf_fleet_msgs::msg::Location>& path, const std::string& task_id) {
    EnsureSportClientInit();

    if (path.size() == 1) {
        double dist = std::hypot(path.back().x - current_sport_state_.position()[0], path.back().y - current_sport_state_.position()[1]);
        if (dist < 0.1) {
            RCLCPP_INFO(node_->get_logger(), "[%s] Received 1-waypoint in-place path (dist: %.2f m). Skipping execution.", task_id.c_str(), dist);
            current_task_id_ = task_id;
            current_path_.clear();
            current_path_index_ = 0;
            executing_path_ = false;
            return;
        }
    } else if (path.size() > 1) {
        // Skip execution if the final destination is very close
        double dist_to_goal = std::hypot(path.back().x - current_sport_state_.position()[0], path.back().y - current_sport_state_.position()[1]);
        if (dist_to_goal < 0.2) {
            RCLCPP_INFO(node_->get_logger(), "[%s] Robot is already at the final destination (dist: %.2f m). Skipping execution.", task_id.c_str(), dist_to_goal);
            current_task_id_ = task_id;
            current_path_.clear();
            current_path_index_ = 0;
            executing_path_ = false;
            return;
        }
    }

    current_task_id_ = task_id;
    current_path_ = path;
    current_path_index_ = 0;
    executing_path_ = true;

    std::vector<unitree::robot::b2::PathPoint> b2_path;
    if (path.empty()) return;

    long long start_time_ns = path[0].t.sec * 1000000000LL + path[0].t.nanosec;
    float last_t = 0.0f;
    float min_dt = 0.1f;
    for (size_t i = 0; i < path.size(); ++i) {
        const auto& wp = path[i];
        unitree::robot::b2::PathPoint pt;
        long long wp_time_ns = wp.t.sec * 1000000000LL + wp.t.nanosec;
        double time_from_start = (wp_time_ns - start_time_ns) / 1e9;
        if (time_from_start < 0) time_from_start = 0;
        if (time_from_start <= last_t) time_from_start = last_t + min_dt;

        pt.timeFromStart = static_cast<float>(time_from_start);
        pt.x = static_cast<float>(wp.x);
        pt.y = static_cast<float>(wp.y);
        pt.yaw = static_cast<float>(wp.yaw);
        if (i == 0) {
            pt.vx = 0.0f;
            pt.vy = 0.0f;
            pt.vyaw = 0.0f;
        } else {
            const auto& prev = b2_path.back();
            float dt = pt.timeFromStart - prev.timeFromStart;
            if (dt < min_dt) dt = min_dt;
            float dx = pt.x - prev.x;
            float dy = pt.y - prev.y;
            float dyaw = pt.yaw - prev.yaw;
            pt.vx = dx / dt;
            pt.vy = dy / dt;
            pt.vyaw = dyaw / dt;
        }
        last_t = pt.timeFromStart;
        b2_path.push_back(pt);
    }

    if (b2_path.size() >= 2) {
        std::vector<unitree::robot::b2::PathPoint> resampled;
        const float step = 0.06f;
        for (size_t i = 0; i + 1 < b2_path.size(); ++i) {
            const auto& a = b2_path[i];
            const auto& b = b2_path[i + 1];
            resampled.push_back(a);
            float dt = b.timeFromStart - a.timeFromStart;
            if (dt < step) continue;
            int n = static_cast<int>(dt / step);
            if (n > 0) {
                float vx = (b.x - a.x) / dt;
                float vy = (b.y - a.y) / dt;
                float vyaw = (b.yaw - a.yaw) / dt;
                for (int k = 1; k < n; ++k) {
                    float t = a.timeFromStart + k * step;
                    unitree::robot::b2::PathPoint p;
                    float dtk = t - a.timeFromStart;
                    p.timeFromStart = t;
                    p.x = a.x + vx * dtk;
                    p.y = a.y + vy * dtk;
                    p.yaw = a.yaw + vyaw * dtk;
                    p.vx = vx;
                    p.vy = vy;
                    p.vyaw = vyaw;
                    resampled.push_back(p);
                }
            }
        }
        resampled.push_back(b2_path.back());
        if (resampled.size() > b2_path.size())
            b2_path.swap(resampled);
    }

    if (b2_path.size() < 2) return;

    if (!motion_setup_done_) {
        int s1 = sport_client_->FreeWalk();
        int s2 = sport_client_->ContinuousGait(true);
        int s3 = sport_client_->SwitchGait(1);
        int s4 = sport_client_->SpeedLevel(1);
        if (s1 == 0 && s2 == 0 && s3 == 0 && s4 == 0) {
            motion_setup_done_ = true;
        } else {
            motion_setup_done_ = true; 
        }
    }

    {
        std::lock_guard<std::mutex> lk(cv_mutex_);
        stop_path_thread_ = true;
    }
    cv_path_thread_.notify_all();
    if (path_thread_.joinable()) {
        path_thread_.join();
    }
    stop_path_thread_ = false;

    path_thread_ = std::thread(&B2Robot::execute_path_batch, this, b2_path);
}

void B2Robot::stop() {
    {
        std::lock_guard<std::mutex> lk(cv_mutex_);
        stop_path_thread_ = true;
    }
    cv_path_thread_.notify_all();
    if (path_thread_.joinable()) {
        path_thread_.join();
    }
    EnsureSportClientInit();
    if(client_initialized_) sport_client_->StopMove();
    executing_path_ = false;
}

void B2Robot::execute_action(const std::string& action, const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) {
    (void)params;
    EnsureSportClientInit();
    if (action == "stand_up") { sport_client_->StandUp(); }
    else if (action == "lie_down") { sport_client_->StandDown(); }
    else if (action == "damp") { sport_client_->Damp(); }
    else if (action == "auto_recovery_on") { sport_client_->AutoRecoverySet(true); }
    else if (action == "auto_recovery_off") { sport_client_->AutoRecoverySet(false); }
    else if (action == "balance_stand") { sport_client_->BalanceStand(); }
    else if (action == "recovery_stand") { sport_client_->RecoveryStand(); }
    else if (action == "free_walk") { sport_client_->FreeWalk(); }
    else if (action == "vision_walk_on") { sport_client_->VisionWalk(true); }
    else if (action == "vision_walk_off") { sport_client_->VisionWalk(false); }
    else if (action == "continuous_gait_on") { sport_client_->ContinuousGait(true); }
    else if (action == "continuous_gait_off") { sport_client_->ContinuousGait(false); }
    else if (action == "gait_idle") { sport_client_->SwitchGait(0); }
    else if (action == "gait_trot") { sport_client_->SwitchGait(1); }
    else if (action == "gait_trot_running") { sport_client_->SwitchGait(2); }
    else if (action == "gait_climb_stair") { sport_client_->SwitchGait(3); }
    else if (action == "gait_crawl") { sport_client_->SwitchGait(4); }
    else if (action == "speed_level_low") { sport_client_->SpeedLevel(0); }
    else if (action == "speed_level_medium") { sport_client_->SpeedLevel(1); }
    else if (action == "speed_level_high") { sport_client_->SpeedLevel(2); }
    else if (action == "look_up") { sport_client_->Euler(0.0, -0.3, 0.0); }
    else if (action == "look_down") { sport_client_->Euler(0.0, 0.3, 0.0); }
    else if (action == "reset_pose") { sport_client_->Euler(0.0, 0.0, 0.0); }
    else if (action == "height_low") { sport_client_->BodyHeight(-0.1); }
    else if (action == "height_high") { sport_client_->BodyHeight(0.1); }
    else if (action == "height_normal") { sport_client_->BodyHeight(0.0); }
}

void B2Robot::move(double vx, double vy, double vyaw) {
    EnsureSportClientInit();
    if (client_initialized_) {
        sport_client_->Move(static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vyaw));
    }
}

void B2Robot::move_to_pos(double x, double y, double yaw) {
    EnsureSportClientInit();
    if (client_initialized_) {
        RCLCPP_INFO(node_->get_logger(), "B2 MoveToPos requested: x=%.2f, y=%.2f, yaw=%.2f", x, y, yaw);
        sport_client_->MoveToPos(static_cast<float>(x), static_cast<float>(y), static_cast<float>(yaw));
    }
}

void B2Robot::populate_state(rmf_fleet_msgs::msg::RobotState& robot_state) {
    if (!state_received_) return;

    robot_state.battery_percent = get_battery(); 
    robot_state.location.x = current_sport_state_.position()[0];
    robot_state.location.y = current_sport_state_.position()[1];
    robot_state.location.yaw = current_sport_state_.imu_state().rpy()[2];
    
    if (executing_path_) {
        if (current_path_index_ < current_path_.size()) {
            const auto& target = current_path_[current_path_index_];
            double dx = robot_state.location.x - target.x;
            double dy = robot_state.location.y - target.y;
            double d = std::sqrt(dx*dx + dy*dy);
            if (d < 0.5) {
                size_t next_idx = current_path_index_ + 1;
                if (executing_path_ && next_idx >= current_path_.size()) {
                    // Stay at last waypoint
                } else {
                    current_path_index_ = next_idx;
                }
            }
        }
        if (current_path_index_ < current_path_.size()) {
            robot_state.path.assign(current_path_.begin() + current_path_index_, current_path_.end());
        }
        robot_state.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_MOVING;
    } else {
        robot_state.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
    }
}

double B2Robot::get_battery() {
    if (low_state_received_) {
        return static_cast<double>(current_low_state_.bms_state().soc());
    }
    return 100.0;
}

void B2Robot::charge() {
    EnsureSportClientInit();
    RCLCPP_INFO(node_->get_logger(), "B2 charge command received. Initiating StandDown to dock...");
    // Typically, charging for quadruped involves going to the dock and standing down to connect pins.
    // If unitree has a dedicated charge API in BMS, call it here.
    sport_client_->StandDown();
}

} // namespace unitree_manager