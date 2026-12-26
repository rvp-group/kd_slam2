#include "rosbag2_message_writer.h"
#include "ros_conversions.h"
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_storage/topic_metadata.hpp>
#include <rclcpp/time.hpp>

void Rosbag2MessageWriter::open() {
  rosbag2_storage::StorageOptions opts;
  opts.uri        = param_out_path.constValue();
  opts.storage_id = "mcap";
  _writer.open(opts);
  _open = true;
}

void Rosbag2MessageWriter::write(const std::string& topic,
                                 uint64_t ts_ns,
                                 MessageBase& msg) {
  if (!_open) return;
  const auto* conv = kd_ros::toRos(msg);
  if (!conv) return;
  if (_created_topics.insert(topic).second) {
    rosbag2_storage::TopicMetadata tm;
    tm.name                 = topic;
    tm.type                 = conv->ros_type;
    tm.serialization_format = "cdr";
    _writer.create_topic(tm);
  }
  _writer.write(conv->fn(msg), topic, conv->ros_type, rclcpp::Time(static_cast<int64_t>(ts_ns)));
}

void Rosbag2MessageWriter::close() {
  if (!_open) return;
  _open = false;
  _writer.close();
}

void __attribute__((constructor)) kd_io_register_writer() {
  BOSS_REGISTER_CLASS(Rosbag2MessageWriter);
}
