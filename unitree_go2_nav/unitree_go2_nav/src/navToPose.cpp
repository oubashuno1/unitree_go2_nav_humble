// High level control of GO2 using navigation goal from the Nav2 stack.

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "unitree_go2_nav_interfaces/msg/nav_to_pose.hpp"

using namespace std::chrono_literals;

class NavToPose : public rclcpp::Node
{
public:
  NavToPose() : Node("nav_to_pose")
  {
    // Subscriber for smoothed cmd_vel from Nav2
    cmd_vel_sub = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_smoothed", 10,
        std::bind(&NavToPose::cmd_vel_callback, this, std::placeholders::_1));

    // Publisher for nav_twist with same QoS settings as before
    rclcpp::QoS qos_profile(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
    qos_profile.keep_last(50);
    qos_profile.reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
    qos_profile.history(RMW_QOS_POLICY_HISTORY_KEEP_LAST);
    qos_profile.durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

    nav_twist_pub = this->create_publisher<unitree_go2_nav_interfaces::msg::NavToPose>(
        "nav_twist", qos_profile);

    // Timer at 10Hz
    mTimer = this->create_wall_timer(100ms, std::bind(&NavToPose::timer_callback, this));
  }

private:
  rclcpp::TimerBase::SharedPtr mTimer;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub;
  rclcpp::Publisher<unitree_go2_nav_interfaces::msg::NavToPose>::SharedPtr nav_twist_pub;
  geometry_msgs::msg::Twist cmd_vel;
  bool cmd_vel_received = false;

  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    cmd_vel = *msg;
    cmd_vel_received = true;
  }

  void timer_callback()
  {
    if (!cmd_vel_received)
    {
      RCLCPP_WARN(get_logger(), "[NavToPose] cmd_vel not received yet, skipping publishing.");
      return;
    }

    unitree_go2_nav_interfaces::msg::NavToPose nav_msg;
    nav_msg.x = cmd_vel.linear.x;
    nav_msg.y = cmd_vel.linear.y;
    nav_msg.yaw = cmd_vel.angular.z;
    nav_twist_pub->publish(nav_msg);
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavToPose>());
  rclcpp::shutdown();
  return 0;
}
