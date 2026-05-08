#include <rclcpp/rclcpp.hpp>
#include "unitree_b2_manager/gateway_manager.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<unitree_manager::GatewayManager>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
