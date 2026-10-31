#pragma once
#include <functional>
#include "core/device_base.h"
struct UsbGPS : public DeviceBase {
  PARAM(srrg2_core::PropertyString, device,   "serial device, e.g. /dev/ttyUSB0", "",   nullptr);
  PARAM(srrg2_core::PropertyInt,    baudrate, "serial baudrate",                  4800, nullptr);

  void open() override;
  void close() override;
  int numChannels() const override {return 1;}
  ~UsbGPS();
protected:
  void _spin(int timeout_ms) override;
};
