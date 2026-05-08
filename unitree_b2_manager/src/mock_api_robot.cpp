#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/internal/internal_idl_decl/Request_.hpp>
#include <unitree/robot/internal/internal_idl_decl/Response_.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <iostream>
#include <string>
#include <memory>
#include <thread>
#include <chrono>
#include <vector>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <mutex>

// Structure matching Unitree SDK PathPoint (28 bytes)
struct PathPoint {
    float timeFromStart;
    float x;
    float y;
    float yaw;
    float vx;
    float vy;
    float vyaw;
};

class MockApiRobot
{
public:
  MockApiRobot(int32_t domain_id, const std::string& iface)
  {
    try
    {
      unitree::robot::ChannelFactory::Instance()->Init(domain_id, iface);
    }
    catch (const std::exception& e)
    {
      unitree::robot::ChannelFactory::Instance()->Init(domain_id, "");
      std::cerr << "DDS init failed on iface=" << iface << " (" << e.what() << "). Fallback to autodetermine\n";
    }
    resp_pub_api_ = unitree::robot::ChannelFactory::Instance()->CreateSendChannel<unitree_api::msg::dds_::Response_>("api/sport/response");
    resp_pub_rt_  = unitree::robot::ChannelFactory::Instance()->CreateSendChannel<unitree_api::msg::dds_::Response_>("rt/api/sport/response");
    
    // Publish robot state so the manager knows where we are
    state_pub_ = unitree::robot::ChannelFactory::Instance()->CreateSendChannel<unitree_go::msg::dds_::SportModeState_>("rt/sportmodestate");

    sub_req_api_ = std::make_unique<unitree::robot::ChannelSubscriber<unitree_api::msg::dds_::Request_>>("api/sport/request");
    sub_req_rt_ = std::make_unique<unitree::robot::ChannelSubscriber<unitree_api::msg::dds_::Request_>>("rt/api/sport/request");
    sub_req_api_->InitChannel([this](const void* msg){ this->on_request(msg, "api/sport/request"); }, 1);
    sub_req_rt_->InitChannel([this](const void* msg){ this->on_request(msg, "rt/api/sport/request"); }, 1);
    
    std::cout << "MockApiRobot listening on [api/sport/request] and [rt/api/sport/request]\n";
    std::cout << "Publishing state to [rt/sportmodestate]\n";
  }

  void spin()
  {
    while (true)
    {
      update_sim();
      publish_state();
      std::this_thread::sleep_for(std::chrono::milliseconds(200)); // 50Hz
    }
  }

private:
  std::unique_ptr<unitree::robot::ChannelSubscriber<unitree_api::msg::dds_::Request_>> sub_req_api_;
  std::unique_ptr<unitree::robot::ChannelSubscriber<unitree_api::msg::dds_::Request_>> sub_req_rt_;
  unitree::robot::ChannelPtr<unitree_api::msg::dds_::Response_> resp_pub_api_;
  unitree::robot::ChannelPtr<unitree_api::msg::dds_::Response_> resp_pub_rt_;
  unitree::robot::ChannelPtr<unitree_go::msg::dds_::SportModeState_> state_pub_;

  // Simulation State
  float cur_x_ = 10.0f;
  float cur_y_ = -7.0f;
  float cur_yaw_ = 0.0f;
  
  std::mutex path_mutex_;
  std::vector<PathPoint> active_path_;
  std::chrono::steady_clock::time_point path_start_time_;
  bool following_path_ = false;

  void update_sim()
  {
      std::lock_guard<std::mutex> lock(path_mutex_);
      if (!following_path_ || active_path_.empty()) return;

      auto now = std::chrono::steady_clock::now();
      float t = std::chrono::duration<float>(now - path_start_time_).count();

      // Find current segment
      if (t >= active_path_.back().timeFromStart) {
          // Finished
          const auto& last = active_path_.back();
          cur_x_ = last.x;
          cur_y_ = last.y;
          cur_yaw_ = last.yaw;
          following_path_ = false;
          std::cout << "Path finished at t=" << t << "\n";
          return;
      }

      // Simple linear search for segment (path is usually short < 30 points)
      for (size_t i = 0; i < active_path_.size() - 1; ++i) {
          const auto& p0 = active_path_[i];
          const auto& p1 = active_path_[i+1];
          
          if (t >= p0.timeFromStart && t < p1.timeFromStart) {
              // Interpolate
              float segment_dur = p1.timeFromStart - p0.timeFromStart;
              if (segment_dur < 1e-3) continue;
              float alpha = (t - p0.timeFromStart) / segment_dur;
              
              cur_x_ = p0.x + (p1.x - p0.x) * alpha;
              cur_y_ = p0.y + (p1.y - p0.y) * alpha;
              // Yaw interpolation (simplified, assume no wrapping issues for short segments)
              cur_yaw_ = p0.yaw + (p1.yaw - p0.yaw) * alpha;
              break;
          }
      }
  }

  void publish_state()
  {
      if (!state_pub_) return;
      unitree_go::msg::dds_::SportModeState_ msg;
      msg.mode(1); // Normal/Stand
      msg.progress(0.0f);
      msg.gait_type(1);
      msg.position()[0] = cur_x_;
      msg.position()[1] = cur_y_;
      msg.position()[2] = 0.3f; // Height
      msg.velocity()[0] = 0.0f; 
      msg.velocity()[1] = 0.0f;
      msg.yaw_speed(0.0f);
      
      // IMU RPY
      msg.imu_state().rpy()[0] = 0.0f;
      msg.imu_state().rpy()[1] = 0.0f;
      msg.imu_state().rpy()[2] = cur_yaw_;
      
      // Quaternion (optional, but good practice)
      msg.imu_state().quaternion()[0] = 1.0f; // w
      msg.imu_state().quaternion()[1] = 0.0f;
      msg.imu_state().quaternion()[2] = 0.0f;
      msg.imu_state().quaternion()[3] = 0.0f;

      state_pub_->Write(&msg, 1000);
  }

  void on_request(const void* message, const std::string& topic)
  {
    const auto* req = reinterpret_cast<const unitree_api::msg::dds_::Request_*>(message);
    int32_t api_id = req->header().identity().api_id();
    
    std::cout << "MockApiRobot received request api_id=" << api_id << " on " << topic << "\n";
    std::cout << "  > Parameter: " << req->parameter() << "\n";

    // Handle TrajectoryFollow (1018)
    if (api_id == 1018)
    {
        std::lock_guard<std::mutex> lock(path_mutex_);
        const auto& binary = req->binary();
        const std::string& parameter = req->parameter();
        size_t bytes = binary.size();
        size_t pt_size = sizeof(PathPoint);
        
        std::cout << "  > TrajectoryFollow: " << bytes << " bytes binary, " << parameter.size() << " chars parameter.\n";
        
        std::vector<PathPoint> new_batch;

        if (bytes > 0 && bytes % pt_size == 0)
        {
            size_t count = bytes / pt_size;
            new_batch.reserve(count);
            
            const uint8_t* raw = binary.data();
            for (size_t i=0; i<count; ++i) {
                PathPoint pt;
                std::memcpy(&pt, raw + i*pt_size, pt_size);
                new_batch.push_back(pt);
            }
        }
        else if (!parameter.empty())
        {
            // Simple JSON parser for [{"key":val,...},...]
            auto parse_val = [](const std::string& obj, const std::string& key) -> float {
                std::string pattern = "\"" + key + "\":";
                size_t start = obj.find(pattern);
                if (start == std::string::npos) return 0.0f;
                start += pattern.length();
                size_t end = obj.find_first_of(",}", start);
                if (end == std::string::npos) return 0.0f;
                try {
                    return std::stof(obj.substr(start, end - start));
                } catch (...) { return 0.0f; }
            };

            size_t pos = 0;
            while ((pos = parameter.find('{', pos)) != std::string::npos) {
                size_t end = parameter.find('}', pos);
                if (end == std::string::npos) break;
                std::string obj = parameter.substr(pos, end - pos + 1);
                
                PathPoint pt;
                pt.timeFromStart = parse_val(obj, "t_from_start");
                pt.x = parse_val(obj, "x");
                pt.y = parse_val(obj, "y");
                pt.yaw = parse_val(obj, "yaw");
                pt.vx = parse_val(obj, "vx");
                pt.vy = parse_val(obj, "vy");
                pt.vyaw = parse_val(obj, "vyaw");
                
                new_batch.push_back(pt);
                pos = end + 1;
            }
        }

        if (!new_batch.empty()) {
            active_path_ = new_batch; // Replace current path with new batch
            following_path_ = true;
            path_start_time_ = std::chrono::steady_clock::now();
            std::cout << "  > Simulating new batch with " << active_path_.size() << " points. End t=" << active_path_.back().timeFromStart << "\n";
        }
        else
        {
            std::cerr << "  > Error: No valid path data found in binary (" << bytes << " bytes) or parameter.\n";
        }
    }

    unitree_api::msg::dds_::Response_ resp;
    try {
      unitree_api::msg::dds_::ResponseHeader_ hdr;
      hdr.identity(req->header().identity());
      unitree_api::msg::dds_::ResponseStatus_ st;
      st.code(0);
      hdr.status(st);
      resp.header(hdr);
      resp.data("OK");
    } catch (...) {
      // fallback: publish minimal object
    }
    if (resp_pub_api_) resp_pub_api_->Write(resp, 0);
    if (resp_pub_rt_)  resp_pub_rt_->Write(resp, 0);
  }
};

int main(int argc, char** argv)
{
  int32_t domain_id = 0;
  std::string iface = "";
  if (argc >= 2) domain_id = std::stoi(argv[1]);
  if (argc >= 3) iface = argv[2];
  MockApiRobot node(domain_id, iface);
  node.spin();
  return 0;
}
