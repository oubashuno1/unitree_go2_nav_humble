#pragma once

#include "robot_interface.hpp"
#include <rclcpp/rclcpp.hpp>

// Unitree SDK includes
#include <unitree/robot/b2/sport/sport_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/idl/go2/LowState_.hpp>

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

namespace unitree_manager {

class B2Robot : public RobotInterface {
public:
    B2Robot(std::shared_ptr<rclcpp::Node> node,
            const std::string& robot_name,
            const std::string& fleet_name,
            const std::string& dds_config_file,
            int domain_id,
            const std::string& network_interface);

    ~B2Robot() override;

    void init() override;

    void execute_path(const std::vector<rmf_fleet_msgs::msg::Location>& path, const std::string& task_id) override;

    void stop() override;

    void execute_action(const std::string& action, const std::vector<rmf_fleet_msgs::msg::ModeParameter>& params) override;

    void move(double vx, double vy, double vyaw) override;

    void move_to_pos(double x, double y, double yaw) override;

    void populate_state(rmf_fleet_msgs::msg::RobotState& state) override;

    bool is_connected() override;

    double get_battery() override;

    void charge() override;

private:
    void EnsureSportClientInit();
    void HighStateHandler(const void* message);
    void LowStateHandler(const void* message);
    void execute_path_batch(std::vector<unitree::robot::b2::PathPoint> path);

    std::shared_ptr<rclcpp::Node> node_;
    std::string robot_name_;
    std::string fleet_name_;
    std::string dds_config_file_;
    int domain_id_;
    std::string network_interface_;

    std::shared_ptr<unitree::robot::b2::SportClient> sport_client_;
    std::unique_ptr<unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>> state_sub_;
    std::unique_ptr<unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::LowState_>> low_state_sub_;

    unitree_go::msg::dds_::SportModeState_ current_sport_state_;
    unitree_go::msg::dds_::LowState_ current_low_state_;
    bool state_received_ = false;
    bool low_state_received_ = false;
    bool client_initialized_ = false;
    bool motion_setup_done_ = false;

    std::string current_task_id_;
    std::vector<rmf_fleet_msgs::msg::Location> current_path_;
    size_t current_path_index_ = 0;
    std::atomic<bool> executing_path_{false};

    std::thread path_thread_;
    std::atomic<bool> stop_path_thread_{false};
    std::condition_variable cv_path_thread_;
    std::mutex cv_mutex_;
};

} // namespace unitree_manager
