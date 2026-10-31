#pragma once
#include "core/device_base.h"
#include <string>

// read layer of an ouster: fetches the metadata, then dumps the raw udp
// packets. channel 0: lidar, channel 1: imu. No parsing, the sensor stamps
// stay in the payload, the host stamp is the CLOCK_MONOTONIC arrival time
struct OusterSensor : public DeviceBase {
  PARAM(srrg2_core::PropertyString, host,       "ip of the sensor",                                      "", nullptr);
  PARAM(srrg2_core::PropertyInt,    http_port,  "http port of the sensor",                               80, nullptr);
  PARAM(srrg2_core::PropertyString, udp_dest,   "udp destination, empty: our address facing the sensor", "", nullptr);
  PARAM(srrg2_core::PropertyString, lidar_mode, "lidar mode (e.g. 1024x20), empty: untouched",           "", nullptr);

  // sets udp_dest/lidar_mode on the sensor if they differ (the sensor
  // reinitializes and persists them), then reads the metadata.
  // throws if the metadata is incomplete
  void open() override;
  void close() override;
  int numChannels() const override {return 2;}
  ~OusterSensor();
protected:
  void _spin(int timeout_ms) override;
  int _lidar_fd=-1;
  int _imu_fd=-1;
};
