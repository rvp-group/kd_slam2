#pragma once
#include "frame_payload_.h"
#include "kd_slam/utils/tqueue_.h"

namespace kd_slam {
  namespace frame {

    // multithreaded frame queue interface
    // [claudio/gg] mo' ce passano i payload, i Frame veri nascono dentro ar tracker
    template <typename Node_>
    using FrameQueueBase_ = utils::TQueueBase_<FramePayloadPtr_<Node_>>;

  }
}
