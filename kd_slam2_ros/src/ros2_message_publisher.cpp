#include "ros2_message_publisher.h"
#include "ros_conversions.h"
#include "ros_init.h"
#include "srrg_boss/serializable.h"
#include <iostream>
#include <thread>

void Ros2MessagePublisher::open() {
  if (_open)
    return;
  kd_ros::initOnce();
  _node = std::make_shared<rclcpp::Node>("kd_player");
  _clock_pub = _node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  _started = false;
  _open = true;
}

void Ros2MessagePublisher::_wait(uint64_t ts_ns) {
  const float rate = param_rate.constValue();
  if (! _started) {
    _ts0 = ts_ns;
    _wall0 = std::chrono::steady_clock::now();
    _started = true;
    return;
  }
  if (rate <= 0.f || ts_ns <= _ts0)
    return;
  const double dt_s = double(ts_ns - _ts0) * 1e-9 / rate;
  std::this_thread::sleep_until(_wall0 + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                  std::chrono::duration<double>(dt_s)));
}

void Ros2MessagePublisher::write(const std::string& topic, uint64_t ts_ns, MessageBase& msg) {
  if (! _open || ! rclcpp::ok())
    return;
  const auto* conv = kd_ros::toRos(msg);
  if (! conv)
    return;
  auto it = _pubs.find(topic);
  if (it == _pubs.end()) {
    rclcpp::QoS qos(10);
    if (topic == "/tf_static")
      qos = rclcpp::QoS(100).reliable().transient_local();
    it = _pubs.emplace(topic, _node->create_generic_publisher(topic, conv->ros_type, qos)).first;
    std::cerr << "Ros2MessagePublisher| " << topic << " [" << conv->ros_type << "]" << std::endl;
  }
  _wait(ts_ns);
  rosgraph_msgs::msg::Clock clock;
  clock.clock = rclcpp::Time(static_cast<int64_t>(ts_ns));
  _clock_pub->publish(clock);
  it->second->publish(conv->fn(msg));
}

void Ros2MessagePublisher::close() {
  if (! _open)
    return;
  _pubs.clear();
  _clock_pub.reset();
  _node.reset();
  _open = false;
}

Ros2MessagePublisher::~Ros2MessagePublisher() {
  close();
}

void __attribute__((constructor)) kd_io_register_publisher() {
  BOSS_REGISTER_CLASS(Ros2MessagePublisher);
}
