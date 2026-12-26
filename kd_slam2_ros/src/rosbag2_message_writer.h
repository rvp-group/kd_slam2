#pragma once
#include "kd_io/message_writer.h"
#include "kd_io/slam_messages.h"
#include <rosbag2_cpp/writer.hpp>
#include <set>
#include <string>

// ---------------------------------------------------------------------------
// Rosbag2MessageWriter -- MessageWriter backed by rosbag2_cpp (mcap).
// open() uses param_out_path. Topics are created automatically on first write.
// [claudio/gg] i tipi e le conversioni so' quelli de kd_ros::toRos (ros_conversions.h)
// ---------------------------------------------------------------------------
class Rosbag2MessageWriter : public MessageWriter {
public:
  void open() override;
  void write(const std::string& topic, uint64_t ts_ns, MessageBase& msg) override;
  bool isOpen() const override { return _open; }
  void close() override;

private:
  rosbag2_cpp::Writer _writer;
  std::set<std::string> _created_topics;
  bool _open = false;
};
