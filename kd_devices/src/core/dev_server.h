#pragma once
#include "core/device_base.h"
#include "kd_net/tiny_http.h"
#include "srrg_config/property_configurable_vector.h"
#include <mutex>
#include <atomic>
#include <thread>
#include <string>
#include <vector>

// what the web page shows, per device
struct DevStats {
  uint64_t ts=0;
  uint64_t frames=0;
  uint64_t bytes=0;
  int drops=0;
  double freq=0;
  std::unique_ptr<JsonMapItem> toJson() const;
};

// logs a set of devices in one session: on /start opens all of them and
// logs each to <timestamp>_<device name>.{dat,ts,json}, on /stop closes them.
// the devices and their parameters come from the config
struct DevServer : public srrg2_core::Configurable {
  PARAM(srrg2_core::PropertyInt, http_port, "port of the web page", 8080, nullptr);
  PARAM_VECTOR(srrg2_core::PropertyConfigurableVector_<DeviceBase>, devices, "the devices, logged together", nullptr);

  void run(); // blocks until SIGINT
protected:
  void _session(); // session thread body
  void _start();
  void _stop();
  kd_net::HTTPResponse _onRequest(const kd_net::HTTPRequest& req);
  std::string _statsJson();

  std::thread _session_th;
  std::atomic<bool> _session_run{false};
  std::mutex _stats_mtx; // stats are written by the device threads, read by http
  std::string _status="Idle";
  std::string _prefix="none";
  std::vector<DevStats> _stats;
};
