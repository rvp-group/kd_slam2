#pragma once
#include <mutex>
#include <condition_variable>
#include <queue>

namespace kd_slam {
  namespace utils {

    // multithreaded frame queue of fixed capacity
    template <typename Item_>
    struct TQueueBase_ {
      using ItemType=Item_;

      virtual ~TQueueBase_() {}

      // pushes one element in the queue, or stops the caller
      // if the queue exceeds the capacity
      virtual void push(ItemType&& f) = 0;
  
      // pops one element in the queue, or stops the caller
      // if queue is empty blocks
      // returns false on done
      virtual bool pop(ItemType& f) = 0;

      // size accessor
      virtual int size() const = 0;

      // flushes
      virtual void setDone() = 0;

      std::mutex mtx;
      std::condition_variable cv;
      bool done = false;

    };

    template <typename Item_>
    struct TQueue_:  public TQueueBase_<Item_> {
      using Base=TQueueBase_<Item_>;
      using typename Base::ItemType;
      using Base::mtx;
      using Base::cv;
      using Base::done;

      TQueue_(int capacity_=2):capacity(capacity_)  {}
      
      void push(ItemType&& f) override {
        std::unique_lock<std::mutex> lk(mtx);
        cv.wait(lk, [&]{ 
            return capacity<0 
              || drop_when_full 
              || (int)q.size() < capacity;
          });
        if (capacity<0 || (int)q.size()<capacity) {
           q.push(std::move(f));
        } else {
          ++ num_drops;
        }
        lk.unlock();
        cv.notify_one();
      }
  
      // pops one element in the queue, or stops the caller
      // if queue is empty blocks
      // returns false on done
      bool pop(ItemType& f) override {
        std::unique_lock<std::mutex> lk(mtx);
        cv.wait(lk, [&]{ return !q.empty() || done; });
        if (q.empty()) return false;
        f = std::move(q.front());
        q.pop();
        lk.unlock();
        cv.notify_one();
        return true;
      }

      // size accessor
      int size() const override {
        return q.size();
      }
      
      // flushes
      void setDone() override {
        std::lock_guard<std::mutex> lk(mtx);
        done = true;
        cv.notify_all();
      }
      
      std::queue<ItemType> q;
  
     // if capacity negative the queue is unbounded
  
      int capacity;
      // if true the producer that finds the queqe full does not insert
      bool drop_when_full=false;
      int num_drops=0;
    };

  }
}
