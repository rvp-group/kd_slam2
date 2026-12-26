#pragma once
#include "kd_slam/event/event.h"
#include "map_event_.h"
#include <map>
#include <set>
#include <memory>
#include <list>
#include "kd_slam/event/event_dispatcher.h"

namespace kd_slam {
  namespace map {
    using namespace event;
    
    template <typename NodeType_>
    struct MapFrameCollector_ :  public EventDispatcher {
      
      using NodeType     = NodeType_;
      using IsometryType = typename NodeType_::IsometryType;
      using VectorType   = typename NodeType_::VectorType;
      using VelocityVectorType = typename NodeType::Traits::GeometryTraits::VelocityVectorType;
      static constexpr int Dim = NodeType_::Dim;
      using EvAdded = EventFrameAdded_<NodeType_>;
      using EvKF    = EventKeyframeAdded_<NodeType_>;
      using EvOdom  = EventOdometry_<NodeType_>;
      using EvFact  = EventFactorAdded_<NodeType_>;
      using EvPGO   = EventPGOOptimized_<NodeType_>;
      using EvLoop  = EventLoopSearch;
      using EvReloc = EventRelocalize;
      using EvProc  = EventFrameProcessed;
      using EvVel   = EventVelocity_<NodeType_>;
      using EvFacCh = EventFactorChanged;
      using EvReset = EventReset;
      using FrameInfoPtr=std::shared_ptr<EvAdded>;

      bool keep_geometry=false;
      std::map<int, FrameInfoPtr> _frames;
      std::map<int, FrameInfoPtr> _keyframes;
      std::map<int, std::list<std::shared_ptr<EvVel> > > _velocities;
      std::map<size_t, std::shared_ptr<EvFact>> _factors_map;
      std::list<std::shared_ptr<EvFact> > _factors;
      FrameInfoPtr _current;
      MapFrameCollector_();

      // [cl/gg] posa globale de un frame: i KF (kf_ref<0) ce l'hanno gia' in pose_in_kf, l'antri so' KF * pose_in_kf.
      // [cl/gg] false si er KF suo nun l'avemo mai visto: chi chiama decide.
      bool globalPose(const EvAdded& f, IsometryType& pose) const {
        if (f.kf_ref < 0) {
          pose = f.pose_in_kf;
          return true;
        }
        auto it = _keyframes.find(f.kf_ref);
        if (it == _keyframes.end() || ! it->second)
          return false;
        pose = it->second->pose_in_kf * f.pose_in_kf;
        return true;
      }
    };

  } // namespace kd_slam
}
