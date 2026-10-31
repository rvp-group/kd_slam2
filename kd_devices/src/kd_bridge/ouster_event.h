#pragma once
#include <iostream>
#include <string>
#include "kd_slam/event/event.h"

namespace kd_devices {
  struct OusterEvent: public kd_slam::event::EventBase {
    size_t num_imus;
    size_t num_clouds;
    size_t dropped_imus;
    size_t dropped_clouds;
    size_t q_capacity;
    size_t q_size;
    void print(std::ostream& os) const override;
  };
}
