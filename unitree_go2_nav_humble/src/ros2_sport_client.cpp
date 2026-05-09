#include "unitree_go2_nav_humble/ros2_sport_client.hpp"

#include <sstream>

namespace unitree_go2_nav_humble
{

void SportClient::StopMove(unitree_api::msg::Request & req)
{
  req.parameter.clear();
  req.header.identity.api_id = ROBOT_SPORT_API_ID_STOPMOVE;
}

void SportClient::Move(unitree_api::msg::Request & req, float vx, float vy, float vyaw)
{
  std::ostringstream parameter;
  parameter << "{\"x\":" << vx << ",\"y\":" << vy << ",\"z\":" << vyaw << "}";
  req.parameter = parameter.str();
  req.header.identity.api_id = ROBOT_SPORT_API_ID_MOVE;
}

}  // namespace unitree_go2_nav_humble
