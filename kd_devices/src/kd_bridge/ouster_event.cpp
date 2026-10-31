#include "kd_bridge/ouster_event.h"

namespace kd_devices {
  void OusterEvent::print(std::ostream& os) const {
    os<< "[OUSTER] |"
      << " clouds: " << num_clouds << "/"<< dropped_clouds
      << " imus: "   << num_imus << "/"<< dropped_imus
      << " queue: "  << q_size << "/"<< q_capacity;
  }
}
