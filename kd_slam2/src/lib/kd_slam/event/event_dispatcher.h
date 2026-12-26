#pragma once
#include "event.h"
#include "kd_slam/utils/tqueue_.h"
#include <unordered_map>
#include <functional>
#include <typeinfo>
#include <iostream>
#include <deque>
#include <memory>
#include <vector>

namespace kd_slam {
  namespace event {

    // [cl/gg] er dispatcher ci ha sempre la coda, nascosta. Capacita' 0 (default): la coda se sarta e se consegna subito.
    // [cl/gg] capacita' != 0 (-1 = senza limite): pushEvent mette in coda, chi consuma chiama drain() dar thread suo.
    struct EventDispatcher: public EventSink {
      struct HandlerBase {
        virtual void invoke(EventBasePtr) = 0;
      };
      using HandlerMap = std::unordered_map<size_t, std::vector<std::unique_ptr<HandlerBase>>>;

      template <typename T>
      struct Handler_ : public HandlerBase {
        Handler_(std::function<void(std::shared_ptr<T>)> fn_): fn(fn_) {}
        void invoke(EventBasePtr p) override {
          fn(std::static_pointer_cast<T>(p));
        }
        std::function<void(std::shared_ptr<T>)> fn;
      };

      template <typename T>
      void registerCallback(std::function<void(std::shared_ptr<T>)> fn_) {
        auto id = typeid(T).hash_code();
        handlers[id].push_back(std::make_unique<Handler_<T>>(fn_));
        //std::cerr << "EventDispatcher| registerCallback, hash:" << id << std::endl;
      }

      void setCapacity(int capacity);
      void pushEvent(EventBasePtr e) override;  // [cl/gg] guardia: capacita' 0 consegna, sinno' in coda
      // [cl/gg] consegna fino all'urtimo fine frame (is_frame_end), er frame in corso aspetta. Dopo setDone consegna tutto.
      void drain();
      // [cl/gg] co' la coda marca solo la fine: er resto lo consegna er prossimo drain(), dar thread de chi consuma
      void setDone() override;

      std::function<void(EventBasePtr)> on_unknown_event=nullptr;
      // [cl/gg] dove finisce un frame (pe' drain). Null = consegna tutto. Lo mette er collector (EvProc): er dispatcher nun sa de map.
      std::function<bool(const EventBasePtr&)> is_frame_end=nullptr;
      HandlerMap handlers;

    protected:
      void dispatch(EventBasePtr e);  // [cl/gg] chiama i callback, in ordine de registrazione
      int _capacity = 0;
      std::unique_ptr<utils::TQueue_<EventBasePtr>> _queue;
      std::deque<EventBasePtr> _pending;  // [cl/gg] solo dar thread de drain()
    };
  }
}
