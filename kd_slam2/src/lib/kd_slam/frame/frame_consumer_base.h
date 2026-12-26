#pragma once
#include "frame_payload_.h"
#include <memory>

namespace kd_slam {
  namespace frame {

    // [claudio/gg] se magna payload, non Frame: niente piu' dynamic_pointer_cast a ogni giro
    template <typename Node_>
    struct FrameConsumerBase_ {
      using PayloadPtr = FramePayloadPtr_<Node_>;
      // push null to terminate
      void push(PayloadPtr f) {
        if (!f) {
          _onDone();
          return;
        }
        _push(f);
      }
      virtual ~FrameConsumerBase_() = default;
    protected:
      virtual void _push(PayloadPtr f) = 0;
      virtual void _onDone(){}
    };

  } // namespace frame
} // namespace kd_slam
