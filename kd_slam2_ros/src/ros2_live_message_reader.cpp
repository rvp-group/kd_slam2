#include "ros2_live_message_reader.h"
#include "ros_conversions.h"
#include "ros_init.h"
#include "srrg_boss/serializable.h"
#include <chrono>
#include <iostream>
#include <map>
#include <stdexcept>

Ros2LiveMessageReader::Ros2LiveMessageReader() {
  message_queue.reset(new MessageQueueBounded(param_capacity.constValue()));
}

bool Ros2LiveMessageReader::isOpen() const {
  return _open;
}

void Ros2LiveMessageReader::open() {
  if (_open)
    return;
  const auto& topics = param_topics.constValue();
  if (topics.empty())
    throw std::runtime_error("Ros2LiveMessageReader| no topics: live je devi di' cosa ascolta'");
  message_queue->capacity = param_capacity.constValue();
  message_queue->drop_when_full = true;

  kd_ros::initOnce();
  _node = std::make_shared<rclcpp::Node>("kd_live_reader");

  // [cl/gg] er tipo live nun sta scritto da nessuna parte: s'aspetta che er topic compaia
  std::map<std::string, std::string> types;
  while (rclcpp::ok() && types.size() < topics.size()) {
    auto all = _node->get_topic_names_and_types();
    for (const auto& t : topics) {
      auto it = all.find(t);
      if (it != all.end() && ! it->second.empty())
        types[t] = it->second.front();
    }
    if (types.size() < topics.size()) {
      std::cerr << "Ros2LiveMessageReader| aspetto i topics (" << types.size() << "/" << topics.size() << ")" << std::endl;
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
  if (! rclcpp::ok())
    throw std::runtime_error("Ros2LiveMessageReader| rclcpp morto mentre aspettavo i topics");

  const auto& handlers = kd_ros::fromRosHandlers();
  for (const auto& [topic, type] : types) {
    auto h = handlers.find(type);
    if (h == handlers.end())
      throw std::runtime_error("Ros2LiveMessageReader| topic " + topic + ": tipo " + type + " nun lo so legge");
    auto fn = h->second;
    std::string topic_ = topic;
    // [cl/gg] best effort: er driver ouster pubblica cosi', e una sub reliable nun riceverebbe gnente
    _subs.push_back(_node->create_generic_subscription(
      topic, type, rclcpp::SensorDataQoS(),
      [this, fn, topic_](std::shared_ptr<const rclcpp::SerializedMessage> ser) {
        auto m = fn(ser->get_rcl_serialized_message());
        if (! m)
          return;
        m->topic = topic_;
        m->log_stamp_ns = static_cast<uint64_t>(_node->now().nanoseconds());
        ++_received;
        message_queue->push(std::move(m));
      }));
    std::cerr << "Ros2LiveMessageReader| " << topic << " [" << type << "]" << std::endl;
  }

  QueueMessageReader::open();
  _exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  _exec->add_node(_node);
  _open = true;
  _spin_th = std::thread([this]() {
    pthread_setname_np(pthread_self(), "ros_live");
    _exec->spin();  // [cl/gg] esce co' cancel() o co' lo shutdown de rclcpp
    message_queue->push(nullptr);
    message_queue->setDone();
  });
}

void Ros2LiveMessageReader::close() {
  if (! _open)
    return;
  _exec->cancel();
  if (_spin_th.joinable())
    _spin_th.join();
  std::cerr << "Ros2LiveMessageReader| arrivati: " << _received
            << " buttati: " << message_queue->num_drops << std::endl;
  _subs.clear();
  _exec.reset();
  _node.reset();
  _open = false;
}

Ros2LiveMessageReader::~Ros2LiveMessageReader() {
  close();
}

void __attribute__((constructor)) kd_io_register_live_reader() {
  BOSS_REGISTER_CLASS(Ros2LiveMessageReader);
}
