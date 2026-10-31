#pragma once
#include <thread>
#include "core/device_base.h"
#include "srrg_config/property_configurable.h"
#include "ouster/ouster_parser.h"
#include "kd_io/message_queue.h"
#include "kd_slam/event/event_queue.h"
#include "kd_io/queue_message_reader.h"
namespace kd_devices {
  // reads clouds and imu from an ouster device (live or a dump) through
  // the parser. The reader owns the device: it opens, spins and closes it.
  // live devices drop when the queue is full, replays block
  struct OusterMessageReader:
    public QueueMessageReader,
    public kd_slam::event::EventPublisher {
    PARAM(srrg2_core::PropertyConfigurable_<DeviceBase>, device, "ouster device, live or DeviceFile", nullptr, nullptr);
    PARAM(srrg2_core::PropertyInt,                      capacity, "capacity of the message queue", 100, nullptr);

    OusterMessageReader();
    bool isOpen() const override;
    void open() override;
    void close() override;
    ~OusterMessageReader();
  protected:
    void _run();
    void _push(std::shared_ptr<MessageBase> msg, size_t& num, size_t& dropped);
    OusterParser _parser;
    std::thread _run_th;
    std::atomic<bool> _run_flag {false};
    size_t _num_clouds=0;
    size_t _num_imus=0;
    size_t _dropped_clouds=0;
    size_t _dropped_imus=0;
  };
}
