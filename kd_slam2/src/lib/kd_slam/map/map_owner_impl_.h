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
      for(auto f:_map->factors()){
        pushEvent(std::make_shared<EventFactorChanged>((size_t)f.get(), f->is_enabled));
      }
    }

    template <typename Node_>
    void MapOwner_<Node_>::pushFactorEvents() {
      ICPStats empty{};
      for (auto fac_ : _map->factors()) {
        if (auto fac = std::dynamic_pointer_cast<PGOFactor>(fac_)) {
          pushEvent(std::make_shared<EventFactorAdded>(
            0, fac->from_ref, fac->to_ref,
            fac->Z_from_to, fac->omega_from_to,
            empty, fac->type, (size_t)fac.get()));
        } else if (auto fac = std::dynamic_pointer_cast<MultiViewICPFactor>(fac_)) {
          if (!fac->is_enabled) continue;
          pushEvent(std::make_shared<EventFactorAdded>(
            0, fac->from_ref, fac->to_ref,
            IsometryType::Identity(), PoseHessianType::Zero(),
            empty, fac->type, (size_t)fac.get()));
        } else if (auto fac = std::dynamic_pointer_cast<MultiViewCTICPFactor>(fac_)) {
          if (!fac->is_enabled) continue;
          pushEvent(std::make_shared<EventFactorAdded>(
            0, fac->from_ref, fac->to_ref,
            IsometryType::Identity(), PoseHessianType::Zero(),
            empty, fac->type, (size_t)fac.get()));
        }
      }
    }

    template <typename Node_>
    void MapOwner_<Node_>::pushFrameEvents() {
      using VectorType=typename Node_::VectorType;
      for (auto& [ref, base_frame] : _map->frames()) {
        auto frame = std::dynamic_pointer_cast<Frame>(base_frame);
        if (!frame || !frame->tree) continue;
        auto vpoints = frame->tree->extractVPoints(frame->velocity);
        pushEvent(std::make_shared<EventFrameAdded>(
                                                    frame->ts,
                                                    frame->frame_count,
                                                    -1,
                                                    frame->pose_in_world,
                                                    vpoints,
                                                    FrameAddedCloud,
                                                    VectorType::Zero()));
        ICPStats empty{};
        pushEvent(std::make_shared<EventKeyframeAdded>(
                                                       frame->ts,
                                                       ref,
                                                       frame->frame_count,
                                                       frame->pose_in_world,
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
          poses[ref] = std::static_pointer_cast<Frame>(fb)->pose_in_world;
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
        if (! frame || !frame->tree)
          continue;
        if (! frame->_temp_tree) {
          frame->velocity.setZero();
        }
        frame->tree->applyVelocitiesInPlace(frame->velocity, false);
      }
    }

    template <typename Node_>
    void MapOwner_<Node_>::writePLY(const std::string& filename) {
      ofstream os(filename);
      size_t npts=0;
      for (auto [ref, frame_]: _map->frames() ){
        auto frame=std::dynamic_pointer_cast<Frame>(frame_);
        if (! frame || !frame->tree){
          continue;
        }
        npts+=frame->tree->_num_leaves;
      }
      os << "ply" << endl;
      os << "format binary_little_endian 1.0" << endl;
      os << "element vertex " << npts << endl;
      os << "property float x" << endl;
      os << "property float y" << endl;
      os << "property float z" << endl;
      os << "property float nx" << endl;
      os << "property float ny" << endl;
      os << "property float nz" << endl;
      os << "end_header" << endl;
      for (auto [ref, frame_]: _map->frames() ){
        auto frame=std::dynamic_pointer_cast<Frame>(frame_);
        if (! frame || !frame->tree)
          continue;
        TreeCPU_<Tree_<Node_>> t(*frame->tree);
        auto vpoints=t.extractVPoints(frame->velocity);
        auto iso = frame->pose_in_world;
        float zero=0;
        for (const auto& vp: vpoints) {
          typename Node_::VectorType p=iso*vp.point;
          typename Node_::VectorType n=iso.linear()*vp.normal;
          os.write ((const char*)&p.x(), sizeof(Scalar));
          os.write ((const char*)&p.y(), sizeof(Scalar));
          if constexpr (Node_::Dim==3)
            os.write ((const char*)&p.z(), sizeof(Scalar));
          else 
            os.write ((const char*)&zero, sizeof(Scalar));
          os.write ((const char*)&n.x(), sizeof(Scalar));
          os.write ((const char*)&n.y(), sizeof(Scalar));
          if constexpr (Node_::Dim==3)
            os.write ((const char*)&n.z(), sizeof(Scalar));
          else 
            os.write ((const char*)&zero, sizeof(Scalar));
        }
       
      }
    }

  }
}
