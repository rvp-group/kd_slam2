#pragma once
#include "kd_io/message_writer.h"
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <chrono>
#include <string>
#include <unordered_map>

// [claudio/gg] la sink der translator che nun scrive: pubblica. reader qualsiasi (boss, squeezer, bag) -> topics ROS2.
// [claudio/gg] er ritmo lo da' lo stamp che je passa er translator (log stamp): aspetta finche' wall-wall0 >= (ts-ts0)/rate.
// [claudio/gg] pubblica pure /clock, cosi' chi usa use_sim_time va. /tf_static e' transient_local, se no chi arriva dopo nun lo vede.
class Ros2MessagePublisher : public MessageWriter {
public:
  PARAM(srrg2_core::PropertyFloat, rate, "playback speed: 1 real time, 2 twice as fast, 0 as fast as possible", 1.f, nullptr);

  void open() override;
  void write(const std::string& topic, uint64_t ts_ns, MessageBase& msg) override;
  bool isOpen() const override { return _open; }
  void close() override;
  ~Ros2MessagePublisher();

private:
  void _wait(uint64_t ts_ns);

  rclcpp::Node::SharedPtr _node;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr _clock_pub;
  std::unordered_map<std::string, rclcpp::GenericPublisher::SharedPtr> _pubs;
  bool _open = false;
  bool _started = false;
  uint64_t _ts0 = 0;
  std::chrono::steady_clock::time_point _wall0;
};
