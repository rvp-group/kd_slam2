#include "srrg_boss/serializable.h"
#include "gps/usb_gps.h"
#include "gps/serial_linux.h"
#include <stdexcept>
#include <errno.h>
#include <sys/select.h>
#include <cstring>
#include <iostream>
#include "core/clock_utils.h"
using namespace std;

void UsbGPS::open() {
  const std::string& device=param_device.constValue();
  int baudrate=param_baudrate.constValue();
  fd=serial_open(device.c_str());
  if (fd<0) {
    throw std::runtime_error("USB-GPS, Open");
  }
  serial_set_interface_attribs(fd, baudrate, 0);
  serial_set_blocking(fd, 0);
  _config.reset(new JsonMapItem);
  auto channels=std::make_unique<JsonVectorItem>();
  channels->push_back(std::make_unique<JsonSingleItem>("NMEA_USB_GPS"));
  (*_config)["channels"]=std::move(channels);
  (*_config)["device"]=std::make_unique<JsonSingleItem>(device);
  (*_config)["baudrate"]=std::make_unique<JsonSingleItem>(baudrate);
  if (on_config)
    on_config(*_config);
}

void UsbGPS::close() {
  stop();
  if (fd>0) {
    ::close(fd);
  }
  fd=-1;
}


void UsbGPS::_spin(int timeout_ms) {
  cerr << "GPS RUNNING" << endl;
  uint8_t pending_buffer[1024];
  uint8_t* pending_end=pending_buffer;
  uint64_t prev_ts=0;
  while (spinning) {
    struct timeval timeout=msec2timeval(timeout_ms);
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(fd, &fds);
    int r = select(fd + 1, &fds, 0, 0, &timeout);
    if (r == -1) {
      cerr << "select failed with error: " << strerror(errno) << endl;
      throw std::runtime_error("select");
    }
    if (r == 0) {
      continue;
      // here a timeout passed;
    }
    struct timespec tsp;
    clock_gettime(CLOCK_MONOTONIC, &tsp);
    uint64_t ts=timespec2nsec(tsp); 
    unsigned char buf[1024];
    ssize_t nchars=read(fd, buf,1024);
    if (! nchars)
      continue;
    if (nchars<0)
      throw std::runtime_error("unplugged");
    for (ssize_t i=0; i<nchars; ++i) {
      if (buf[i]=='$') {
        if (on_data && prev_ts) {
          std::string msg(pending_buffer, pending_end);
          cerr << "msg: " << msg;
          on_data(prev_ts, 0, pending_buffer, pending_end-pending_buffer);
        }
        prev_ts=ts;
        pending_end=pending_buffer;
      }
      *pending_end=buf[i];
      ++pending_end;
    }
  }
};

UsbGPS::~UsbGPS(){
  close();
}

static void __attribute__((constructor)) registerUsbGPS() {
  BOSS_REGISTER_CLASS(UsbGPS);
}
