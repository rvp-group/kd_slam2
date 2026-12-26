#include "rosbag2_message_reader.h"
#include "ros_conversions.h"
#include <rosbag2_transport/reader_writer_factory.hpp>
#include <rosbag2_storage/storage_filter.hpp>

// ---------------------------------------------------------------------------
// Rosbag2MessageReader methods
// ---------------------------------------------------------------------------

void Rosbag2MessageReader::open() {
  const auto& path   = param_bag_path.constValue();
  const auto& topics = param_topics.constValue();

  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = path;
  _reader = rosbag2_transport::ReaderWriterFactory::make_reader(storage_options);
  _reader->open(storage_options);

  const auto& type_map = kd_ros::fromRosHandlers();

  // Build topic -> handler from bag metadata + type registry
  std::vector<std::string> filter_topics;
  for (const auto& meta : _reader->get_metadata().topics_with_message_count) {
    const std::string& topic_name = meta.topic_metadata.name;
    const std::string& type_name  = meta.topic_metadata.type;

    // TF static topics are always subscribed regardless of the topics filter
    bool is_tf = (type_name == "tf2_msgs/msg/TFMessage");
    if (!is_tf && !topics.empty()) {
      bool found = false;
      for (const auto& t : topics) if (t == topic_name) { found = true; break; }
      if (!found) continue;
    }

    auto it = type_map.find(type_name);
    if (it == type_map.end()) {
      std::cerr << "[Rosbag2MessageReader] unsupported type " << type_name
                << " on topic " << topic_name << " -- skipping\n";
      continue;
    }
    _handlers[topic_name] = it->second;
    if (param_raw_clouds.constValue() && type_name == "sensor_msgs/msg/PointCloud2")
      _handlers[topic_name] = kd_ros::pc2ToRaw;
    filter_topics.push_back(topic_name);
  }

  if (!filter_topics.empty()) {
    rosbag2_storage::StorageFilter filter;
    filter.topics = filter_topics;
    _reader->set_filter(filter);
  }
  _good = true;
}

std::shared_ptr<MessageBase>
Rosbag2MessageReader::readOne(const std::string& topic,
                              uint64_t /*offset*/,
                              uint64_t stamp_ns,
                              uint64_t stamp_tol_ns) {
  auto it = _handlers.find(topic);
  if (it == _handlers.end()) return nullptr;
  _reader->seek(stamp_ns);
  while (_reader->has_next()) {
    auto bag_msg = _reader->read_next();
    if (bag_msg->topic_name != topic) continue;
    auto dt = static_cast<int64_t>(bag_msg->recv_timestamp) - static_cast<int64_t>(stamp_ns);
    if (std::abs(dt) < (int64_t)stamp_tol_ns) {
      auto m = it->second(*bag_msg->serialized_data);
      if (!m) continue;
      m->topic        = topic;
      m->log_stamp_ns = static_cast<uint64_t>(bag_msg->recv_timestamp);
      return m;
    }
    if (dt > 10000) return nullptr;
  }
  return nullptr;
}

std::shared_ptr<MessageBase> Rosbag2MessageReader::readOne() {
  while (_reader->has_next()) {
    auto bag_msg = _reader->read_next();
    auto it = _handlers.find(bag_msg->topic_name);
    if (it == _handlers.end()) continue;
    auto m = it->second(*bag_msg->serialized_data);
    if (!m) continue;
    m->topic        = bag_msg->topic_name;
    m->log_stamp_ns = static_cast<uint64_t>(bag_msg->recv_timestamp);
    return m;
  }
  _good = false;
  return nullptr;
}

void __attribute__((constructor)) kd_io_register_reader() {
  BOSS_REGISTER_CLASS(Rosbag2MessageReader);
}
