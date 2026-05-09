// Bridge Nav2 velocity output to the Unitree Go2 navigation twist interface.

#include <exception>
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "unitree_go2_nav_interfaces/msg/nav_to_pose.hpp"

using namespace std::chrono_literals;

enum class State
{
  IDLE,
};

class NavToPose : public rclcpp::Node
{
public:
  NavToPose() : Node("nav_to_pose")
  {
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_smoothed", 10,
      std::bind(&NavToPose::cmd_vel_callback, this, std::placeholders::_1));

    rclcpp::QoS qos_profile(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
    qos_profile.keep_last(50);
    qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    qos_profile.history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);
    qos_profile.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

    nav_comp_msg_pub_ = this->create_publisher<unitree_go2_nav_interfaces::msg::NavToPose>(
      "nav_twist", qos_profile);

    timer_ = this->create_wall_timer(100ms, std::bind(&NavToPose::timer_callback, this));
  }

private:
  void cmd_vel_callback(const geometry_msgs::msg::Twist msg)
  {
    cmd_vel_ = msg;
    cmd_vel_received_ = true;
  }

  void timer_callback()
  {
    if (!cmd_vel_received_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "[NavToPose] cmd_vel not received yet.");
      return;
    }

    if (robot_state_ != State::IDLE) {
      throw std::logic_error("Unhandled state.");
    }

    unitree_go2_nav_interfaces::msg::NavToPose msg;
    msg.x = cmd_vel_.linear.x;
    msg.y = cmd_vel_.linear.y;
    msg.yaw = cmd_vel_.angular.z;
    nav_comp_msg_pub_->publish(msg);
  }

  rclcpp::TimerBase::SharedPtr timer_;
  State robot_state_ = State::IDLE;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<unitree_go2_nav_interfaces::msg::NavToPose>::SharedPtr nav_comp_msg_pub_;
  geometry_msgs::msg::Twist cmd_vel_;
  bool cmd_vel_received_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavToPose>());
  rclcpp::shutdown();
  return 0;
}
