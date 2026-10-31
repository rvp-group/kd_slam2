#pragma once
#include "frame_queue_base.h"

namespace kd_slam {
  namespace frame {

    // blocking frame queue of fixed capacity
    using FrameQueueBounded = utils::TQueue_<std::shared_ptr<FrameBase>>;

  }
}
