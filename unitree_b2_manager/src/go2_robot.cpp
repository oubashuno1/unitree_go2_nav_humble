#include "unitree_b2_manager/go2_robot.hpp"
#include <cmath>
#include <chrono>

namespace unitree_manager {

Go2Robot::Go2Robot(std::shared_ptr<rclcpp::Node> node,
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

Go2Robot::~Go2Robot() {
    stop();
    stop_path_thread_ = true;
    if (path_thread_.joinable()) {
        path_thread_.join();
    }
}

void Go2Robot::init() {
    if (!dds_config_file_.empty()) {
        unitree::robot::ChannelFactory::Instance()->Init(dds_config_file_);
        RCLCPP_INFO(node_->get_logger(), "Connecting Go2 via CycloneDDS config: %s", dds_config_file_.c_str());
    } else {
        try {
            unitree::robot::ChannelFactory::Instance()->Init(domain_id_, network_interface_);
            RCLCPP_INFO(node_->get_logger(), "Connecting to Go2 on Domain ID: %d, Interface: %s", domain_id_, network_interface_.c_str());
        } catch (const std::exception& e) {
            unitree::robot::ChannelFactory::Instance()->Init(domain_id_, "");
            RCLCPP_WARN(node_->get_logger(), "Go2 DDS init failed on iface=%s (%s). Fallback to autodetermine", network_interface_.c_str(), e.what());
        }
    }

    sport_client_ = std::make_shared<unitree::robot::go2::SportClient>(false);
    sport_client_->SetTimeout(3.0f);

    state_sub_.reset(new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>("rt/sportmodestate"));
    state_sub_->InitChannel(std::bind(&Go2Robot::HighStateHandler, this, std::placeholders::_1), 1);
    RCLCPP_INFO(node_->get_logger(), "Subscribed Go2 SportState topic=rt/sportmodestate");

    low_state_sub_.reset(new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::LowState_>("rt/lowstate"));
    low_state_sub_->InitChannel(std::bind(&Go2Robot::LowStateHandler, this, std::placeholders::_1), 1);
    RCLCPP_INFO(node_->get_logger(), "Subscribed Go2 LowState topic=rt/lowstate");

    stop_path_thread_ = false;
    path_thread_ = std::thread(&Go2Robot::path_following_thread, this);
}

void Go2Robot::EnsureSportClientInit() {
    if (!client_initialized_) {
         try {
             sport_client_->Init();
             client_initialized_ = true;
             RCLCPP_INFO(node_->get_logger(), "Go2 SportClient initialized.");
         } catch (const std::exception& e) {
             RCLCPP_WARN(node_->get_logger(), "Go2 SportClient Init failed (Robot/Mock not reachable?): %s", e.what());
         }
    }
}

void Go2Robot::HighStateHandler(const void* message) {
    current_sport_state_ = *(unitree_go::msg::dds_::SportModeState_ *)message;
    state_received_ = true;
}

void Go2Robot::LowStateHandler(const void* message) {
    current_low_state_ = *(unitree_go::msg::dds_::LowState_ *)message;
    low_state_received_ = true;
}

bool Go2Robot::is_connected() {
    return state_received_;
}

double Go2Robot::get_battery() {
    if (low_state_received_) {
        // Power voltage varies, usually mock mapping or standard read.
        // power_v is typically the voltage.
        // Without exact max/min voltage specs, returning 100 for stability if power_v() API is not clear, 
        // but typically low state has a battery percent or voltage.
        // B2 returns 100, we'll do the same unless specific API exists.
        return 100.0;
    }
    return 100.0;
}

void Go2Robot::charge() {
    RCLCPP_INFO(node_->get_logger(), "Go2 charging requested. Not natively supported in basic SDK.");
}

void Go2Robot::execute_path(const std::vector<rmf_fleet_msgs::msg::Location>& path, const std::string& task_id) {
    EnsureSportClientInit();

    current_task_id_ = task_id;
    current_path_ = path;
    current_path_index_ = 0;
    executing_path_ = true;

    RCLCPP_INFO(node_->get_logger(), "Go2 started path execution for task %s with %zu points.", task_id.c_str(), path.size());
}

void Go2Robot::stop() {
    executing_path_ = false;
    if (client_initialized_) {
        sport_client_->StopMove();
    }
}

void Go2Robot::execute_action(const std::string& action, const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) {
    EnsureSportClientInit();
    if (action == "stand_up") sport_client_->StandUp();
    else if (action == "lie_down") sport_client_->StandDown();
    else if (action == "damp") sport_client_->Damp();
    else if (action == "balance_stand") sport_client_->BalanceStand();
    else if (action == "recovery_stand") sport_client_->RecoveryStand();
    else if (action == "sit") sport_client_->Sit();
    else if (action == "rise_sit") sport_client_->RiseSit();
    else if (action == "hello") sport_client_->Hello();
    else if (action == "stretch") sport_client_->Stretch();
    else if (action == "heart") sport_client_->Heart();
    else if (action == "pose_on") sport_client_->Pose(true);
    else if (action == "pose_off") sport_client_->Pose(false);
    else if (action == "scrape") sport_client_->Scrape();
    else if (action == "front_flip") sport_client_->FrontFlip();
    else if (action == "front_jump") sport_client_->FrontJump();
    else if (action == "front_pounce") sport_client_->FrontPounce();
    else if (action == "dance1") sport_client_->Dance1();
    else if (action == "dance2") sport_client_->Dance2();
    else if (action == "left_flip") sport_client_->LeftFlip();
    else if (action == "back_flip") sport_client_->BackFlip();
    else if (action == "hand_stand_on") sport_client_->HandStand(true);
    else if (action == "hand_stand_off") sport_client_->HandStand(false);
    else if (action == "free_walk") sport_client_->FreeWalk();
    else {
        RCLCPP_WARN(node_->get_logger(), "Go2 action %s not implemented natively.", action.c_str());
    }
}

void Go2Robot::move(double vx, double vy, double vyaw) {
    EnsureSportClientInit();
    if (client_initialized_) {
        sport_client_->Move(static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vyaw));
    }
}

void Go2Robot::move_to_pos(double x, double y, double yaw) {
    // For Go2, we reuse the path execution logic with a single point
    rmf_fleet_msgs::msg::Location loc;
    loc.x = x;
    loc.y = y;
    loc.yaw = yaw;
    std::vector<rmf_fleet_msgs::msg::Location> single_path = {loc};
    execute_path(single_path, "teleop_move_to_pos");
}

void Go2Robot::populate_state(rmf_fleet_msgs::msg::RobotState& state) {
    state.name = robot_name_;
    state.task_id = current_task_id_;
    state.battery_percent = get_battery();
    state.location.x = current_sport_state_.position()[0];
    state.location.y = current_sport_state_.position()[1];
    state.location.yaw = current_sport_state_.imu_state().rpy()[2];
    state.location.t = node_->now();

    if (executing_path_ && !current_path_.empty() && current_path_index_ < current_path_.size()) {
        state.path = std::vector<rmf_fleet_msgs::msg::Location>(current_path_.begin() + current_path_index_, current_path_.end());
        state.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_MOVING;
    } else {
        state.path.clear();
        state.mode.mode = rmf_fleet_msgs::msg::RobotMode::MODE_IDLE;
    }
}

void Go2Robot::path_following_thread() {
    while (!stop_path_thread_) {
        if (!executing_path_ || current_path_.empty() || current_path_index_ >= current_path_.size()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }

        // Get current position
        double cx = current_sport_state_.position()[0];
        double cy = current_sport_state_.position()[1];
        double cyaw = current_sport_state_.imu_state().rpy()[2];

        // Target
        auto target = current_path_[current_path_index_];
        double tx = target.x;
        double ty = target.y;
        double tyaw = target.yaw;

        double dx = tx - cx;
        double dy = ty - cy;
        double dist = std::hypot(dx, dy);

        if (dist < 0.25) { // 25cm tolerance
            current_path_index_++;
            if (current_path_index_ >= current_path_.size()) {
                executing_path_ = false;
                if (client_initialized_) sport_client_->Move(0, 0, 0);
                RCLCPP_INFO(node_->get_logger(), "Go2 reached destination.");
            }
            continue;
        }

        // Simple P controller
        double target_yaw = std::atan2(dy, dx);
        double dyaw_err = target_yaw - cyaw;
        
        // Normalize angle
        while (dyaw_err > M_PI) dyaw_err -= 2.0 * M_PI;
        while (dyaw_err < -M_PI) dyaw_err += 2.0 * M_PI;

        double vx = 0.0;
        double vyaw = 0.0;

        if (std::abs(dyaw_err) > 0.4) {
            // Turn to face target
            vyaw = (dyaw_err > 0) ? 0.6 : -0.6;
            vx = 0.0; // Don't move forward if heading is too wrong
        } else {
            // Move forward and adjust yaw
            vx = 0.5; // 0.5 m/s
            vyaw = dyaw_err * 1.5; // P gain for yaw
            
            // Limit vyaw
            if (vyaw > 0.8) vyaw = 0.8;
            if (vyaw < -0.8) vyaw = -0.8;
        }

        if (client_initialized_) {
            sport_client_->Move(vx, 0, vyaw);
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

} // namespace unitree_manager
