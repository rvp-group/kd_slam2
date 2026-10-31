#pragma once
#include "core/device_base.h"
#include <fstream>
#include <string>

// replays a dump <base>.{json,dat,ts} written by PacketLogger as if it was
// the device: open emits on_config, spin emits on_data, as fast as possible.
// spinning goes false at the end of the dump
struct DeviceFile : public DeviceBase {
  PARAM(srrg2_core::PropertyString, base_filename, "dump to replay: <base>.{json,dat,ts}", "", nullptr);

  void open() override;
  void close() override;
  int numChannels() const override {return _num_channels;}
  bool isLive() const override {return false;}
  ~DeviceFile();
protected:
  void _spin(int timeout_ms) override;
  std::unique_ptr<JsonItemBase> _json;
  std::ifstream _ts;
  const uint8_t* _data=nullptr;
  size_t _data_size=0;
  int _num_channels=0;
};
