#include "core/device_base.h"

void DeviceBase::spin(int timeout_ms){
  if (spinning)
    return;
  spinning=true;
  _spin(timeout_ms);
}

void DeviceBase::startSpin(int timeout_ms){
  _spin(timeout_ms);
}


void DeviceBase::start(int timeout_ms)
{
  if (listener_th.joinable()) 
    return;
  if (spinning)
    return;
  spinning=true;
  listener_th=std::thread(&DeviceBase::startSpin, this, timeout_ms);
}

// stops the streaming
void DeviceBase::stop() {
  spinning=false;
  if (listener_th.joinable()) 
    listener_th.join();
}

DeviceBase::~DeviceBase(){}
