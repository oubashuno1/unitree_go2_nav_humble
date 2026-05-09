#include <algorithm>
#include <cmath>
#include <chrono>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "unitree_api/msg/request.hpp"
#include "unitree_go/msg/sport_mode_state.hpp"
#include "unitree_go2_nav_interfaces/msg/nav_to_pose.hpp"
#include "unitree_go2_nav_humble/ros2_sport_client.hpp"

using std::placeholders::_1;
using namespace std::chrono_literals;

namespace unitree_go2_nav_humble
{

class HighLevelCtrl : public rclcpp::Node
{
public:
  HighLevelCtrl() : Node("high_level_ctrl")
  {
    control_period_ms_ = declare_parameter<int>("control_period_ms", 20);
    command_timeout_s_ = declare_parameter<double>("command_timeout_s", 0.5);
    stop_epsilon_ = declare_parameter<double>("stop_epsilon", 0.001);
    max_vx_ = declare_parameter<double>("max_vx", 0.5);
    max_vy_ = declare_parameter<double>("max_vy", 0.2);
    max_vyaw_ = declare_parameter<double>("max_vyaw", 1.0);
    sport_state_topic_ = declare_parameter<std::string>("sport_state_topic", "sportmodestate");
    sport_request_topic_ = declare_parameter<std::string>("sport_request_topic", "/api/sport/request");
    nav_twist_topic_ = declare_parameter<std::string>("nav_twist_topic", "nav_twist");

    state_sub_ = create_subscription<unitree_go::msg::SportModeState>(
      sport_state_topic_, 10, std::bind(&HighLevelCtrl::state_callback, this, _1));

    req_pub_ = create_publisher<unitree_api::msg::Request>(sport_request_topic_, 10);

    rclcpp::QoS qos_profile(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
    qos_profile.keep_last(50);
    qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    qos_profile.history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);
    qos_profile.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

    nav_msg_sub_ = create_subscription<unitree_go2_nav_interfaces::msg::NavToPose>(
      nav_twist_topic_, qos_profile, std::bind(&HighLevelCtrl::nav_msg_callback, this, _1));

    timer_ = create_wall_timer(
      std::chrono::milliseconds(control_period_ms_), std::bind(&HighLevelCtrl::timer_callback, this));

    RCLCPP_INFO(
      get_logger(),
      "Unitree high_level_ctrl started: %s -> %s, max=[%.2f, %.2f, %.2f]",
      nav_twist_topic_.c_str(), sport_request_topic_.c_str(), max_vx_, max_vy_, max_vyaw_);
  }

private:
  void timer_callback()
  {
    const bool command_timed_out = !last_cmd_time_.nanoseconds() ||
      ((now() - last_cmd_time_).seconds() > command_timeout_s_);

    const double vx = command_timed_out ? 0.0 : clamp(cmd_vel_.linear.x, -max_vx_, max_vx_);
    const double vy = command_timed_out ? 0.0 : clamp(cmd_vel_.linear.y, -max_vy_, max_vy_);
    const double vyaw = command_timed_out ? 0.0 : clamp(cmd_vel_.angular.z, -max_vyaw_, max_vyaw_);

    if (std::abs(vx) < stop_epsilon_ && std::abs(vy) < stop_epsilon_ && std::abs(vyaw) < stop_epsilon_) {
      sport_client_.StopMove(req_);
    } else {
      sport_client_.Move(req_, static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(vyaw));
    }

    req_pub_->publish(req_);
  }

  void state_callback(unitree_go::msg::SportModeState::SharedPtr data)
  {
    if (!initial_state_received_) {
      initial_state_received_ = true;
      RCLCPP_INFO(
        get_logger(), "Initial Go2 sport state position: [%.3f, %.3f], yaw %.3f",
        data->position[0], data->position[1], data->imu_state.rpy[2]);
    }
  }

  void nav_msg_callback(const unitree_go2_nav_interfaces::msg::NavToPose msg)
  {
    cmd_vel_.linear.x = msg.x;
    cmd_vel_.linear.y = msg.y;
    cmd_vel_.angular.z = msg.yaw;
    last_cmd_time_ = now();
  }

  static double clamp(double value, double min_value, double max_value)
  {
    return std::max(min_value, std::min(value, max_value));
  }

  int control_period_ms_;
  double command_timeout_s_;
  double stop_epsilon_;
  double max_vx_;
  double max_vy_;
  double max_vyaw_;
  std::string sport_state_topic_;
  std::string sport_request_topic_;
  std::string nav_twist_topic_;

  bool initial_state_received_ = false;
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  geometry_msgs::msg::Twist cmd_vel_;
  unitree_api::msg::Request req_;
  SportClient sport_client_;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<unitree_go::msg::SportModeState>::SharedPtr state_sub_;
  rclcpp::Subscription<unitree_go2_nav_interfaces::msg::NavToPose>::SharedPtr nav_msg_sub_;
  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr req_pub_;
};

}  // namespace unitree_go2_nav_humble

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<unitree_go2_nav_humble::HighLevelCtrl>());
  rclcpp::shutdown();
  return 0;
}
