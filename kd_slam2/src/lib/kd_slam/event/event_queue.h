#pragma once
#include "event.h"
#include "kd_slam/utils/tqueue_.h"

namespace kd_slam {
  namespace event {

    // buffers the events, flush() fans them out to the sinks
    struct EventQueue: public EventPublisher {
      void pushEvent(EventBasePtr ev) override; // pushes it to the queue
      void flush();                             // publishes all queued events
      bool pop(EventBasePtr& ev);               // takes one event, does not publish it

      void setDone() override ;
      bool isDone() const;
      size_t size() const;
    protected:
      utils::TQueue_<EventBasePtr> q{-1};       // unbounded
    };

  }
}
