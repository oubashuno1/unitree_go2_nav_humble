#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/idl/go2/IMUState_.hpp>
#include <unitree/idl/go2/PathPoint_.hpp>
#include <unitree/idl/go2/TimeSpec_.hpp>
#include <chrono>
#include <thread>
#include <string>
#include <array>
#include <cstdint>
#include <cmath>
#include <iostream>

int main(int argc, char** argv)
{
  int32_t domain_id = 0;
  std::string network_interface = "";
  std::string topic = "rt/sportmodestate";
  if (argc >= 2)
    domain_id = std::stoi(argv[1]);
  if (argc >= 3)
    network_interface = argv[2];
  if (argc >= 4)
    topic = argv[3];
  double base_x = 11.651602439031224;
  double base_y = -6.966331952521823;
  double base_yaw = 0.0;
  if (argc >= 5)
    base_x = std::stod(argv[4]);
  if (argc >= 6)
    base_y = std::stod(argv[5]);
  if (argc >= 7)
    base_yaw = std::stod(argv[6]);

  try {
    unitree::robot::ChannelFactory::Instance()->Init(domain_id, network_interface);
  } catch (const std::exception& e) {
    unitree::robot::ChannelFactory::Instance()->Init(domain_id, "");
    std::cerr << "DDS init failed on iface=" << network_interface << " (" << e.what() << "). Fallback to autodetermine\n";
  }
  auto pub = unitree::robot::ChannelFactory::Instance()->CreateSendChannel<::unitree_go::msg::dds_::SportModeState_>(topic);

  float t = 0.0f;
  while (true)
  {
    ::unitree_go::msg::dds_::SportModeState_ state;

    auto now = std::chrono::system_clock::now().time_since_epoch();
    int64_t nsec = std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
    int32_t sec = static_cast<int32_t>(nsec / 1000000000);
    uint32_t nsec_part = static_cast<uint32_t>(nsec % 1000000000);
    ::unitree_go::msg::dds_::TimeSpec_ ts;
    ts.sec(sec);
    ts.nanosec(nsec_part);
    state.stamp(ts);

    state.error_code(0);

    ::unitree_go::msg::dds_::IMUState_ imu;
    std::array<float, 3> rpy{0.0f, 0.0f, static_cast<float>(base_yaw)};
    imu.rpy(rpy);
    state.imu_state(imu);

    state.mode(0);
    state.progress(0.0f);
    state.gait_type(0);
    state.foot_raise_height(0.0f);

    std::array<float, 3> pos{static_cast<float>(base_x), static_cast<float>(base_y), 0.0f};
    state.position(pos);
    state.body_height(0.0f);

    std::array<float, 3> vel{0.0f, 0.0f, 0.0f};
    state.velocity(vel);
    state.yaw_speed(0.0f);

    std::array<float, 4> range{5.0f, 5.0f, 5.0f, 5.0f};
    state.range_obstacle(range);

    std::array<int16_t, 4> force{0, 0, 0, 0};
    state.foot_force(force);

    std::array<float, 12> foot_pos{};
    state.foot_position_body(foot_pos);

    std::array<float, 12> foot_speed{};
    state.foot_speed_body(foot_speed);

    std::array<::unitree_go::msg::dds_::PathPoint_, 10> path{};
    state.path_point(path);

    pub->Write(state, 0);

    t += 0.05f;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return 0;
}
