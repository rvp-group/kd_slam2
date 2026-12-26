#pragma once
#include "frame_queue_base.h"

namespace kd_slam {
  namespace frame {

    // blocking frame queue of fixed capacity
    template <typename Node_>
    using FrameQueueBounded_ = utils::TQueue_<FramePayloadPtr_<Node_>>;

  }
}
