#pragma once
namespace kd_slam {
  namespace map {
    using namespace kd_slam::frame;
    using namespace std;
    
    
    template <typename NodeType_>
    void MapOwner_<NodeType_>::saveFrames() {
      for (auto [ref, frame_]: _map->frames()) {
        auto frame = std::dynamic_pointer_cast<typename MapType::Frame>(frame_);
        if (! frame)
          continue;
        frame->save();
      }
    }

    template <typename NodeType_>
    void MapOwner_<NodeType_>::restoreFrames() {
      for (auto [ref, frame_]: _map->frames()) {
        auto frame = std::dynamic_pointer_cast<Frame>(frame_);
        if (! frame)
          continue;
        frame->restore();
      }
    }

    template <typename Node_>
    void MapOwner_<Node_>::pushFactorUpdateEvents() {
      for(auto f:_map->kdFactors()){
        pushEvent(std::make_shared<EventFactorChanged>((size_t)f.get(), f->enabled()));
      }
    }

    template <typename Node_>
    void MapOwner_<Node_>::pushFactorEvents() {
      // [cl/gg] se annunciano TUTTI, pure i disabilitati (is_enabled): un EvFacCh trova sempre la chiave sua.
      // [cl/gg] er viewer i disabilitati nun li disegna.
      ICPStats empty{};
      for (auto fac_ : _map->kdFactors()) {
        std::shared_ptr<EventFactorAdded> ev;
        if (auto fac = std::dynamic_pointer_cast<PGOFactor>(fac_)) {
          ev = std::make_shared<EventFactorAdded>(
            0, fac->fromRef(), fac->toRef(),
            fac->measurement(), fac->informationMatrix(),
            empty, fac->type, (size_t)fac.get());
        } else if (auto fac = std::dynamic_pointer_cast<MultiViewICPFactor>(fac_)) {
          ev = std::make_shared<EventFactorAdded>(
            0, fac->fromRef(), fac->toRef(),
            IsometryType::Identity(), PoseHessianType::Zero(),
            empty, fac->type, (size_t)fac.get());
        } else if (auto fac = std::dynamic_pointer_cast<MultiViewCTICPFactor>(fac_)) {
          ev = std::make_shared<EventFactorAdded>(
            0, fac->fromRef(), fac->toRef(),
            IsometryType::Identity(), PoseHessianType::Zero(),
            empty, fac->type, (size_t)fac.get());
        }
        if (! ev)
          continue;
        ev->is_enabled = fac_->enabled();
        pushEvent(ev);
      }
    }

    template <typename Node_>
    void MapOwner_<Node_>::pushFrameEvents() {
      using VectorType=typename Node_::VectorType;
      for (auto& [ref, base_frame] : _map->frames()) {
        auto frame = std::dynamic_pointer_cast<Frame>(base_frame);
        if (!frame || !frame->tree()) continue;
        auto vpoints = frame->tree()->extractVPoints(frame->velocity);
        pushEvent(std::make_shared<EventFrameAdded>(
                                                    frame->ts(),
                                                    frame->frame_count,
                                                    -1,
                                                    frame->estimate(),
                                                    vpoints,
                                                    FrameAddedCloud,
                                                    VectorType::Zero()));
        ICPStats empty{};
        pushEvent(std::make_shared<EventKeyframeAdded>(
                                                       frame->ts(),
                                                       ref,
                                                       frame->frame_count,
                                                       frame->estimate(),
                                                       empty));
      }
    }

    
    template <typename Node_>
    void MapOwner_<Node_>::pushOptimizeEvent(double ts, const std::string& message) {
      // if (_optimizer) {
      //   _optimizer->sync();
      // }
      if (! event_sinks.empty()) {
        std::map<int, IsometryType> poses;
        for (auto& [ref, fb] : _map->frames())
          poses[ref] = std::static_pointer_cast<Frame>(fb)->estimate();
        // we shoot the optimizer string only when in off-line mode (ts=0);
        pushEvent(std::make_shared<EventPGOOptimized>(ts, std::move(poses), message));
      }
    }
  
    template <typename Node_>
    void MapOwner_<Node_>::pushFrameProcessedEvent(double ts, KDStatus _status) {
      pushEvent(std::make_shared<EventFrameProcessed>(_status,-1,-1,-1,-1));
    }

    
    template <typename Node_>
    void MapOwner_<Node_>::applyKFVelocities() {
      for (auto [ref, frame_]: _map->frames() ){
        auto frame=std::dynamic_pointer_cast<Frame>(frame_);
        if (! frame || !frame->tree())
          continue;
        if (! frame->_temp_tree) {
          frame->velocity.setZero();
        }
        frame->tree()->applyVelocitiesInPlace(frame->velocity, false);
      }
    }

  }
}
