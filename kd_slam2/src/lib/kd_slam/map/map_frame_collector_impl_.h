#include "map_frame_collector_.h"

namespace kd_slam{
  namespace map {

    template <typename NodeType_>
    MapFrameCollector_<NodeType_>::MapFrameCollector_(){
      // [cl/gg] pe' chi gira in coda (setCapacity != 0): er frame finisce co' EvProc
      is_frame_end = [](const EventBasePtr& e) {
        return std::dynamic_pointer_cast<EvProc>(e) != nullptr;
      };
      registerCallback<EvAdded>([this](std::shared_ptr<EvAdded> ev_) {
        if (ev_->reason==FrameAddedMop) {
          if (keep_geometry) {
            auto it=_frames.find(ev_->count);
            if (it==_frames.end())
              return;
            it->second->vpoints=ev_->vpoints;
          }
          return;
        }
        auto ev=std::make_shared<EvAdded>(*ev_);
        
        _frames[ev->count]=ev;

        auto previous=_current;
        _current=ev;
        
        // cloud deletion
        if (!previous) // no prev, nofin 2 do
          return;
        if (previous->count==_current->count) // same as  bfo, nofin
          return;
        if (! keep_geometry || previous->kf_ref>=0 ) { // no wanna keep geometry OR previous was not a kf, we blast the cloud
          previous->vpoints.clear();
          previous->vpoints.shrink_to_fit();
        }
         
      });

      registerCallback<EvOdom>([this](std::shared_ptr<EvOdom> ev) {
        if (!_current)
          return;
        _current->kf_ref=ev->kf_ref;
        _current->pose_in_kf = ev->pose_in_kf;
      }
        );

      registerCallback<EvKF>([this](std::shared_ptr<EvKF> ev) {
        if (! _current)
          return;
        _keyframes[ev->kf_ref]=_current;
        _current->kf_ref=-1;
        _current->pose_in_kf=ev->pose_global;
      });

      registerCallback<EvReloc>([this](std::shared_ptr<EvReloc> ev) {
        if (! _current)
          return;
      });
    
      registerCallback<EvFact>([this](std::shared_ptr<EvFact> ev) {
        _factors.push_back(ev);
        _factors_map[ev->key]=ev;
      });

      registerCallback<EvFacCh>([this](std::shared_ptr<EvFacCh> ev) {
        auto it=_factors_map.find(ev->key);
        if (it==_factors_map.end())
          throw std::runtime_error("MapFrameCollector| EvFacCh on unknown factor");  // [cl/gg] chiave che manca = bum
        it->second->is_enabled=ev->enabled;
      });

      registerCallback<EvVel>([this](std::shared_ptr<EvVel> ev) {
        if (_current)
          _velocities[ev->count].push_back(ev);
      });

      registerCallback<EvReset>([this](std::shared_ptr<EvReset> ev) {
        _frames.clear();
        _keyframes.clear();
        _velocities.clear();
        _factors.clear();
        _factors_map.clear();  // [cl/gg] mancava: er viewer dopo un reset ridisegnava i fattori vecchi
        _current.reset();
      });

      registerCallback<EvPGO>([this](std::shared_ptr<EvPGO> ev) {
        for (auto& [ref, global_pose] : ev->poses_after) {
          auto it = _keyframes.find(ref);
          if (it != _keyframes.end())
            it->second->pose_in_kf = global_pose;
        }
      });

      registerCallback<EvProc>([this](std::shared_ptr<EvProc> ev) {
        if (!_current)
          return;
      });
    }

  }
}
