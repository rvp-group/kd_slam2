#pragma once
#include "frame_base.h"
#include "kd_slam/utils/tqueue_.h"

namespace kd_slam {
  namespace frame {

    // multithreaded frame queue interface
    using FrameQueueBase = utils::TQueueBase_<std::shared_ptr<FrameBase>>;

  }
}
