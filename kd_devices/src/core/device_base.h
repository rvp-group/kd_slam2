#pragma once
#include <string>
#include <thread>
#include <atomic>
#include <functional>
#include <stdexcept>
#include "kd_net/json_item.h"
#include "srrg_config/configurable.h"

using namespace kd_net;

struct DeviceBase : public srrg2_core::Configurable {
  // set the device parameters (the PARAMs of the subclass), then open
  virtual void open() { throw std::runtime_error("open() not implemented"); }
  virtual void close()=0;
  void spin(int timeout_ms); // blocking call
  void start(int timeout_ms); // threaded calll, starts and returns immediately
  void stop();  // unlocks spin, if a the listener thread is running it stops it 

  virtual ~DeviceBase()=0;
  virtual int numChannels() const = 0;
  // false for replays: consumers may block instead of dropping
  virtual bool isLive() const {return true;}

  // cb for a new packet, called by spin
  std::function <void(uint64_t ts_mono_nsec,
                      int channel_num,
                      const uint8_t* data,
                      size_t size)> on_data;

  // cb for a new configuration, called on open
  std::function <void(JsonMapItem&)> on_config;
  
protected:
  std::unique_ptr<JsonMapItem> _config;
  void startSpin(int timeout_ms); // non virtual dispatch for spin thread
  virtual void _spin(int timeout_ms)=0; // spin function loops over spinning
  int fd = -1 ;
  std::thread listener_th;
  std::atomic<bool> spinning {false};
};
