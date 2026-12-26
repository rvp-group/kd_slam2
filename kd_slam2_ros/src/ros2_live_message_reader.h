#pragma once
#include "kd_io/queue_message_reader.h"
#include <rclcpp/rclcpp.hpp>
#include <atomic>
#include <thread>
#include <vector>

// [cl/gg] er reader live: se sottoscrive ai topics der config e mette i messaggi in coda, come l'ouster live.
// [cl/gg] conversioni = quelle der rosbag reader (GenericSubscription da' er messaggio serializzato, come er bag).
// [cl/gg] coda piena = se butta er novo (drop_when_full de TQueue, come l ouster live); la decimazione in base alla coda verra dopo.
// [claudio] er contesto rclcpp lo accenne open(), si nun e' gia' acceso (ros_init.h).
class Ros2LiveMessageReader : public QueueMessageReader {
public:
  PARAM(srrg2_core::PropertyInt, capacity, "capacity of the message queue, full = drop", 10, nullptr);

  Ros2LiveMessageReader();
  void open() override;
  bool isOpen() const override;
  void close() override;
  ~Ros2LiveMessageReader();

private:
  rclcpp::Node::SharedPtr _node;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> _exec;
  std::vector<rclcpp::GenericSubscription::SharedPtr> _subs;
  std::thread _spin_th;
  std::atomic<bool> _open {false};
  std::atomic<size_t> _received {0};  // [cl/gg] pe' sape' quanti n'ha buttati a chiusura
};
