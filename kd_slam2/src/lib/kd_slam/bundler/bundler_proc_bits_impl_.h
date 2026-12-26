#pragma once
namespace kd_slam {
  namespace slam {

    template <typename T_>
    bool BundlerProc_<T_>::isGPU() const {
      if (_multi_icp_aligner)   return _multi_icp_aligner->isGPU();
      if (_multi_cticp_aligner) return _multi_cticp_aligner->isGPU();
      return false;
    }

    template <typename T_>
    void BundlerProc_<T_>::addPoseNoise(float t_sigma, float r_sigma) {
      static constexpr int Dim=NodeType::Dim;
      using PerturbationPoseType = typename ICPType::PerturbationPoseType;
      for (auto& [_, f_] :_map->frames()) {
        FramePtr f = dynamic_pointer_cast<Frame>(f_);
        PerturbationPoseType n=PerturbationPoseType::Random();
        for (int i=0; i<Dim;++i)
          n(i)*=t_sigma;
        for (int i=Dim; i<PerturbationPoseType::RowsAtCompileTime; ++i)
          n(i)*=r_sigma;
        IsometryType iso_n=NodeType::GeometryTraits::expmap(n);
        if (f->status()!=VariableBase::Fixed) {
          f->setEstimate(f->estimate()*iso_n);
        } 
      }
      pushFrameEvents();
      pushEvent(std::make_shared<EventFrameProcessed>(Ready, 0.0, 0.0, 0.0, 0.0));
   }

    template <typename T_>
    void BundlerProc_<T_>::addVelNoise(float tv_sigma, float rv_sigma) {
      static constexpr int Dim=NodeType::Dim;
      using PerturbationPoseType = typename ICPType::PerturbationPoseType;
      for (auto& [_, f_] :_map->frames()) {
        FramePtr f = dynamic_pointer_cast<Frame>(f_);
        PerturbationPoseType n=PerturbationPoseType::Random();
        for (int i=0; i<Dim;++i)
          n(i)*=tv_sigma;
        for (int i=Dim; i<PerturbationPoseType::RowsAtCompileTime; ++i)
          n(i)*=rv_sigma;
        if (f->status()!=VariableBase::Fixed) {
          f->tree()->applyVelocitiesInPlace(n);
        }
      }
      pushFrameEvents(); 
      pushEvent(std::make_shared<EventFrameProcessed>(Ready, 0.0, 0.0, 0.0, 0.0));
    }

    template <typename T_>
    void BundlerProc_<T_>::syncParams() {
      if (!_param_changed)
        return;
      BaseType::syncParams();
      _multi_icp_aligner   = std::dynamic_pointer_cast<ICPType>(param_multi_icp_aligner.constValue());
      _multi_cticp_aligner = std::dynamic_pointer_cast<CTICPType>(param_multi_cticp_aligner.constValue());
      
    }

    // [cl/gg] er pacco de soje pe'r cure, fatto ar volo dai PARAM
    template <typename T_>
    MatchThresholds BundlerProc_<T_>::cureThresholds() const {
      // {{inlier_ratio, score, coverage, overlap}, chi2_spatial, min_hops, max_hops, slack}
      return {{param_cure_min_inlier_ratio.constValue(), param_cure_min_score.constValue(), 0.5f, 0.f},
              100.f, -1, -1, 0.f};
    }

    template <typename T_>
    bool BundlerProc_<T_>::addFactor(MultiViewICPFactorPtr f) {
      bool result = _map->addFactor(f);
      if (!result)
        return result;
      ICPStats empty{};
      pushEvent(std::make_shared<EventFactorAdded>(0,
                                                   f->fromRef(),
                                                   f->toRef(),
                                                   IsometryType::Identity(),
                                                   PoseHessianType::Identity(),
                                                   empty,
                                                   f->type,
                                                   (size_t)f.get()));
      return result;
    }

    template <typename T_>
    bool BundlerProc_<T_>::addFactor(MultiViewCTICPFactorPtr f) {
      bool result = _map->addFactor(f);
      if (!result)
        return result;
      ICPStats empty{};
      pushEvent(std::make_shared<EventFactorAdded>(0,
                                                   f->fromRef(),
                                                   f->toRef(),
                                                   IsometryType::Identity(),
                                                   PoseHessianType::Identity(),
                                                   empty,
                                                   f->type,
                                                   (size_t)f.get()));
      return result;
    }

    template <typename T_>
    bool BundlerProc_<T_>::addFactor(PGOFactorPtr f) {
      bool result = _map->addFactor(f);
      if (!result)
        return result;
      pushEvent(std::make_shared<EventFactorAdded>(0,
                                                   f->fromRef(),
                                                   f->toRef(),
                                                   f->measurement(),
                                                   f->informationMatrix(),
                                                   f->stats,
                                                   f->type,
                                                   (size_t)f.get()));
      return result;
    }

  } // namespace slam
} // namespace kd_slam
