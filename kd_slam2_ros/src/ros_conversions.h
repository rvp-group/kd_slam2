#pragma once
#include "kd_io/slam_messages.h"
#include <rclcpp/serialized_message.hpp>
#include <rcutils/types/uint8_array.h>
#include <memory>
#include <string>
#include <unordered_map>

// [claudio/gg] tutte le conversioni kd <-> ROS stanno qua: bag reader, live reader, bag writer e publisher
// [claudio/gg] parlano tutti in serializzato (cdr), quindi una tabella pe' verso e basta.
namespace kd_ros {

  // ROS -> kd: tipo ROS (es. "sensor_msgs/msg/Imu") -> deserializzatore
  using FromRosFn = std::shared_ptr<MessageBase> (*)(const rcutils_uint8_array_t&);
  const std::unordered_map<std::string, FromRosFn>& fromRosHandlers();

  // la PointCloud2 cosi' com'e', i byte spostati e non interpretati (raw_clouds der reader)
  std::shared_ptr<MessageBase> pc2ToRaw(const rcutils_uint8_array_t& data);

  // kd -> ROS: er tipo ROS e chi serializza
  struct ToRos {
    std::string ros_type;
    rclcpp::SerializedMessage (*fn)(const MessageBase&);
  };
  // nullptr se er tipo de m nun se sa converti'
  const ToRos* toRos(const MessageBase& m);

} // namespace kd_ros
