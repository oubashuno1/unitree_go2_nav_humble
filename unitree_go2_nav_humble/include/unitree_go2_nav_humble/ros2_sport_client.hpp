#ifndef UNITREE_GO2_NAV_HUMBLE__ROS2_SPORT_CLIENT_HPP_
#define UNITREE_GO2_NAV_HUMBLE__ROS2_SPORT_CLIENT_HPP_

#include <cstdint>
#include "unitree_api/msg/request.hpp"

namespace unitree_go2_nav_humble
{

constexpr int32_t ROBOT_SPORT_API_ID_DAMP = 1001;
constexpr int32_t ROBOT_SPORT_API_ID_BALANCESTAND = 1002;
constexpr int32_t ROBOT_SPORT_API_ID_STOPMOVE = 1003;
constexpr int32_t ROBOT_SPORT_API_ID_STANDUP = 1004;
constexpr int32_t ROBOT_SPORT_API_ID_STANDDOWN = 1005;
constexpr int32_t ROBOT_SPORT_API_ID_RECOVERYSTAND = 1006;
constexpr int32_t ROBOT_SPORT_API_ID_EULER = 1007;
constexpr int32_t ROBOT_SPORT_API_ID_MOVE = 1008;
constexpr int32_t ROBOT_SPORT_API_ID_SIT = 1009;
constexpr int32_t ROBOT_SPORT_API_ID_RISESIT = 1010;
constexpr int32_t ROBOT_SPORT_API_ID_SWITCHGAIT = 1011;
constexpr int32_t ROBOT_SPORT_API_ID_TRIGGER = 1012;
constexpr int32_t ROBOT_SPORT_API_ID_BODYHEIGHT = 1013;
constexpr int32_t ROBOT_SPORT_API_ID_FOOTRAISEHEIGHT = 1014;
constexpr int32_t ROBOT_SPORT_API_ID_SPEEDLEVEL = 1015;
constexpr int32_t ROBOT_SPORT_API_ID_HELLO = 1016;
constexpr int32_t ROBOT_SPORT_API_ID_STRETCH = 1017;
constexpr int32_t ROBOT_SPORT_API_ID_TRAJECTORYFOLLOW = 1018;
constexpr int32_t ROBOT_SPORT_API_ID_CONTINUOUSGAIT = 1019;
constexpr int32_t ROBOT_SPORT_API_ID_CONTENT = 1020;
constexpr int32_t ROBOT_SPORT_API_ID_WALLOW = 1021;
constexpr int32_t ROBOT_SPORT_API_ID_DANCE1 = 1022;
constexpr int32_t ROBOT_SPORT_API_ID_DANCE2 = 1023;
constexpr int32_t ROBOT_SPORT_API_ID_GETBODYHEIGHT = 1024;
constexpr int32_t ROBOT_SPORT_API_ID_GETFOOTRAISEHEIGHT = 1025;
constexpr int32_t ROBOT_SPORT_API_ID_GETSPEEDLEVEL = 1026;
constexpr int32_t ROBOT_SPORT_API_ID_SWITCHJOYSTICK = 1027;
constexpr int32_t ROBOT_SPORT_API_ID_POSE = 1028;
constexpr int32_t ROBOT_SPORT_API_ID_SCRAPE = 1029;
constexpr int32_t ROBOT_SPORT_API_ID_FRONTFLIP = 1030;
constexpr int32_t ROBOT_SPORT_API_ID_FRONTJUMP = 1031;
constexpr int32_t ROBOT_SPORT_API_ID_FRONTPOUNCE = 1032;

class SportClient
{
public:
  void StopMove(unitree_api::msg::Request & req);
  void Move(unitree_api::msg::Request & req, float vx, float vy, float vyaw);
};

}  // namespace unitree_go2_nav_humble

#endif  // UNITREE_GO2_NAV_HUMBLE__ROS2_SPORT_CLIENT_HPP_
