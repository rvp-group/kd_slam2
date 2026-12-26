#pragma once
#include "mop_base_.h"
#include <algorithm>
#include <array>
#include "kd_slam/map/map_event_.h"
#include <iostream>

namespace kd_slam {
  namespace mop {

    template <typename Node_>
    void MopBase_<Node_>::reset() {
      if (_proc_thread.joinable()) {
        _pending.setDone();
        _proc_thread.join();
      }
      _clearClouds();
      _lmap.reset();  // [claudio] was _lmap->clear(): left a stale lmap, the next kf got no voxels -> segfault
      _n_at_open=0;   // [claudio]
      _in_flight=0;   // [claudio]
      cycles_elapsed=0;
      _pending.done=false;
    }

    template <typename Node_>
    void MopBase_<Node_>::_clearClouds(){
      while (!_to_clear.empty()){
        auto f=_to_clear.front();
        _to_clear.pop();
        f->points.reset();
        f->normals.reset();
      }
    }

    template <typename Node_>
    void MopBase_<Node_>::polish(bool discard) {
      auto& lmap=*_lmap;
      if (discard) {
        int min_hits=param_min_hits.constValue();
        auto when_to_kill=[min_hits](const Voxel& v) {
          return v.hits<min_hits;
        };
        lmap.erase(std::remove_if(lmap.begin(), lmap.end(), when_to_kill), lmap.end());
      }

      Scalar res=param_voxel_res.constValue();
      if (res<=0 || lmap.empty())
        return;

      // grid key of each voxel mean, same scheme as the voxelizer
      // (sort the keys, merge consecutive equal ones)
      using IndexType=std::array<int, Dim>;
      struct Entry {
        IndexType idx;
        size_t pos;
        inline bool operator<(const Entry& other) const {
          return idx<other.idx;
        }
      };

      const Scalar ires=Scalar(1.)/res;
      std::vector<Entry> entries(lmap.size());
      for (size_t i=0; i<lmap.size(); ++i) {
        const auto& v=lmap[i];
        VectorType mean=v.sum*(Scalar(1.)/v.hits);
        for (int c=0; c<Dim; ++c) {
          entries[i].idx[c]=(int) std::floor(mean(c)*ires);
        }
        entries[i].pos=i;
      }
      std::sort(entries.begin(), entries.end());

      // merge: sums and counters add up, the mean stays weighted by hits
      std::vector<Voxel> dest;
      dest.reserve(entries.size());
      dest.push_back(lmap[entries[0].pos]);

      for (size_t i=1; i<entries.size(); ++i) {
        const auto& v=lmap[entries[i].pos];
        if (entries[i-1]<entries[i]) {
          dest.push_back(v);
          continue;
        }
        auto& d=dest.back();
        d.sum+=v.sum;
        d.nsum+=v.nsum;
        d.hits+=v.hits;
        d.misses+=v.misses;
        d.last_ts=std::max(d.last_ts, v.last_ts);
      }
      if (discard)
        dest.shrink_to_fit();
      lmap=std::move(dest);
    }

    template <typename Node_>
    void MopBase_<Node_>::addFrame(std::shared_ptr<FramePayloadType> src,
                                   const IsometryType& pose_in_kf) {
      syncParams();
      if (! src) {
        waitIdle();
        _clearClouds();
        return;
      }
      if (! _pending.capacity) {
        _addFrame (src, pose_in_kf);
        _to_clear.push(src);
        return;
      } 
      auto runner=[this]() {
        pthread_setname_np(pthread_self(), "mop");
        Job j;
        while ( _pending.pop(j)) {
          _addFrame (j.frame, j.pose_in_kf);
          _to_clear.push(std::move(j.frame));
          j=Job{};
          std::lock_guard<std::mutex> lk(mtx);
          if (--_in_flight==0)
            cv_idle.notify_all();
        }
      };

      if (! _proc_thread.joinable()) {
        _proc_thread=std::thread(runner);
      }
      {
        std::lock_guard<std::mutex> lk(mtx);
        ++_in_flight;
      }
      _pending.push(Job{src, pose_in_kf});
    }

    template <typename Node_>
    void MopBase_<Node_>::_waitIdle() {
      std::unique_lock<std::mutex> lk(mtx);
      cv_idle.wait(lk, [&]{ return _in_flight==0; });
    }

    template <typename Node_>
    int64_t MopBase_<Node_>::closeFrame(std::shared_ptr<FramePayloadType> prev,
                                        std::shared_ptr<FramePayloadType> next) {
      syncParams();
      if (_pending.capacity) {
        _waitIdle();
      }
      return _closeFrame (prev, next);
    }
    
    template <typename Node_>
    void MopBase_<Node_>::_addFrame(std::shared_ptr<FramePayloadType> src,
                              const IsometryType& pose_in_kf) {
      if (! _lmap) {
        std::cerr << "first frame!" << std::endl;
        src->voxels=std::make_shared<std::vector<Voxel>>();
        _lmap=src->voxels;
        _n_at_open=0;
      }
      
      auto& lmap=*_lmap;
      if (! (src->points && src->normals))
        return; 
      ++ cycles_elapsed;
      mop(lmap, pose_in_kf, *src->points, *src->normals, IsometryType::Identity());
      if (param_polish_cycles.constValue()>0 && cycles_elapsed>=param_polish_cycles.constValue()) {
        auto t0=utils::getNow();
        polish(false);
        t_polish=utils::getDurationMs(t0);
        cycles_elapsed=0;
      }
      
      pushEvent(std::make_shared<map::EventMop>(t_proj_cloud,
                                           t_proj_map,
                                           t_mop,
                                           t_polish,
                                           num_adds,
                                           num_merges,
                                           num_replaces,
                                           lmap.size(),
                                           true_replaces,
                                           src->ts));

    }

    template <typename Node_>
    int64_t MopBase_<Node_>::_closeFrame(std::shared_ptr<FramePayloadType> prev,
                                        std::shared_ptr<FramePayloadType> next) {
      auto& lmap=*_lmap;
      int64_t n_points=0;
      if (prev) {
        polish();
        int64_t points_after=lmap.size();
        n_points= points_after-_n_at_open;
      }
      if (! next->voxels)
        next->voxels=std::make_shared<std::vector<Voxel>>();
      _lmap=next->voxels;
      _n_at_open=_lmap->size();
      cycles_elapsed=0;
      _clearClouds();
      return n_points;
    }
    
    template <typename Node_>
    void MopBase_<Node_>::syncParams() {
      if (! _params_changed)
        return;

      merge_threshold = param_merge_threshold.constValue();
      remove_ratio    = param_remove_ratio.constValue();

      const Scalar deg = Scalar(M_PI/180.);

      CoordinateType  sizes;
      FCoordinateType amin, amax;
      sizes(0) = param_cols.constValue();
      amin(0)  = param_azimuth_min.constValue()*deg;
      amax(0)  = param_azimuth_max.constValue()*deg;

      if constexpr (Dim==3) {
        sizes(1) = param_rows.constValue();
        amin(1)  = param_elevation_min.constValue()*deg;
        amax(1)  = param_elevation_max.constValue()*deg;
      }

      _resizeImages(sizes, amin, amax);
      _pending.capacity=param_queue_size.constValue();
      _params_changed = false;
      
    }


    template <typename Node_>
    MopBase_<Node_>::~MopBase_(){
      reset();
    }
  }
}
