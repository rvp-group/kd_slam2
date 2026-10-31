#include "event_queue.h"

namespace kd_slam {
  namespace event {

    void EventQueue::pushEvent(EventBasePtr ev)  {
      q.push(std::move(ev));
    }

    bool EventQueue::pop(EventBasePtr& ev)  {
      return q.pop(ev);
    }

    void EventQueue::flush() {
      EventBasePtr e;
      while (size() && pop(e))
        EventPublisher::pushEvent(e);
    }

    void EventQueue::setDone()  {
      q.setDone();
      EventPublisher::setDone();
    }

    bool EventQueue::isDone() const  {
      return q.done;
    };

    size_t EventQueue::size() const {
      return q.size();
    }
  }
}
