#include "event_dispatcher.h"
#include <algorithm>

namespace kd_slam {
  namespace event {

    void EventDispatcher::setCapacity(int capacity) {
      _capacity = capacity;
      _pending.clear();
      if (_capacity == 0)
        _queue.reset();
      else
        _queue.reset(new utils::TQueue_<EventBasePtr>(_capacity));
    }

    void EventDispatcher::pushEvent(EventBasePtr e) {
      if (! _queue) {
        dispatch(e);
        return;
      }
      _queue->push(std::move(e));
    }

    void EventDispatcher::drain() {
      if (! _queue)
        return;
      EventBasePtr e;
      while (_queue->size() && _queue->pop(e))
        _pending.push_back(e);
      auto end = _pending.end();
      if (! _queue->done && is_frame_end) {
        auto last = std::find_if(_pending.rbegin(), _pending.rend(), is_frame_end);
        if (last == _pending.rend())
          return;
        end = last.base();
      }
      for (auto it = _pending.begin(); it != end; ++it)
        dispatch(*it);
      _pending.erase(_pending.begin(), end);
    }

    void EventDispatcher::setDone() {
      if (_queue)
        _queue->setDone();
    }

    void EventDispatcher::dispatch(EventBasePtr e) {
      auto id=typeid(*e).hash_code();
      auto it=handlers.find(id);
      if (it==handlers.end()){
        if (on_unknown_event)
          on_unknown_event(e);
        return;
      }
      for (auto& h: it->second) {
        h->invoke(e);
      }
    }

  }
}
