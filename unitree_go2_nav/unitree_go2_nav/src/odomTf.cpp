#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"

using std::placeholders::_1;

class OdomTfPublisher : public rclcpp::Node
{
public:
  OdomTfPublisher()
  : Node("odom_tf_publisher")
  {
    // Create a TransformBroadcaster to send transforms over tf2
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    // Subscribe to the GO2 odometry topic
    odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/utlidar/robot_odom", 10, std::bind(&OdomTfPublisher::odom_callback, this, _1));

    // Publisher to republish odometry on /odom for Nav2 and other nodes
    odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    // Broadcast odom->base_link TF
    geometry_msgs::msg::TransformStamped transformStamped;
    transformStamped.header.stamp = msg->header.stamp;
    transformStamped.header.frame_id = "odom";
    transformStamped.child_frame_id = "base_link";
    transformStamped.transform.translation.x = msg->pose.pose.position.x;
    transformStamped.transform.translation.y = msg->pose.pose.position.y;
    transformStamped.transform.translation.z = msg->pose.pose.position.z;
    transformStamped.transform.rotation = msg->pose.pose.orientation;
    tf_broadcaster_->sendTransform(transformStamped);

    // Republish the odometry message on /odom for Nav2
    odom_publisher_->publish(*msg);

    RCLCPP_DEBUG(this->get_logger(), "Broadcasted tf from odom to base_link and republished on /odom");
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<OdomTfPublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
