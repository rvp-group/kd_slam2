#pragma once
#include <functional>
#include "core/device_base.h"
#include <linux/videodev2.h>

struct V4LCamera: public DeviceBase {

  PARAM(srrg2_core::PropertyString, device,       "v4l device, e.g. /dev/video0", "",                nullptr);
  PARAM(srrg2_core::PropertyInt,    width,        "image width",                  640,               nullptr);
  PARAM(srrg2_core::PropertyInt,    height,       "image height",                 480,               nullptr);
  PARAM(srrg2_core::PropertyInt,    pixel_format, "v4l fourcc, default JPEG",     V4L2_PIX_FMT_JPEG, nullptr);

  void open() override;
  void close() override;
  int numChannels() const override {return 1;}
  ~V4LCamera();
protected:
  void _spin(int timeout_ms) override;
  void init(); 
  void fini();
  struct buffer_t {
    uint8_t* start=0;
    size_t length=0;
  };

  buffer_t head;        // buffer for the current image
  size_t buffer_count=0;
  buffer_t* buffers;    // image buffers four nimage buffers
  // copies of the params, taken at open
  std::string device;
  int width=0;
  int height=0;
  int pixel_format=0;
};
