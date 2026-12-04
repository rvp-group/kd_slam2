#pragma once
#include "frame_base.h"
#include <memory>

namespace kd_slam {
  namespace frame {

    struct FrameConsumerBase {
      // push null to terminate
      void push(std::shared_ptr<FrameBase> f) {
        if (!f) {
          _onDone();
          return;
        }
        _push(f);
      }
      virtual ~FrameConsumerBase() = default;
    protected:
      virtual void _push(std::shared_ptr<FrameBase> f) = 0;
      virtual void _onDone(){}
    };

  } // namespace frame
} // namespace kd_slam
