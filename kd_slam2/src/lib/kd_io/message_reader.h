#pragma once
#include "slam_messages.h"
#include "srrg_config/configurable.h"
#include "srrg_property/property_vector.h"
#include "kd_slam/event/event_queue.h"
#include <memory>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
// MessageReader -- abstract Configurable interface for reading typed messages.
// Concrete subclasses (e.g. Rosbag2MessageReader) live in kd_io.
// ---------------------------------------------------------------------------
struct MessageReader : public srrg2_core::Configurable {
  PARAM(srrg2_core::PropertyString,               bag_path, "input bag path",    "", nullptr);
  PARAM_VECTOR(srrg2_core::PropertyVector_<std::string>, topics, "topics to read", nullptr);

  virtual void open()  = 0;
  virtual bool isGood() const = 0;
  virtual bool isOpen() const = 0;
  virtual std::shared_ptr<MessageBase> readOne() = 0;
  virtual std::shared_ptr<MessageBase> readOne(const std::string& topic,
                                               uint64_t file_offset,
                                               uint64_t stamp_ns,
                                               uint64_t stamp_tolerance_ns=1000) = 0;
  // this is to catch the read events and dispatch stats if needed
  virtual void setEventQueue(std::shared_ptr<kd_slam::event::EventQueue> eq);
  
  virtual void close();
  virtual ~MessageReader();
};
