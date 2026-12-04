#pragma once
namespace kd_slam {
  namespace slam {
    using namespace kd_slam::frame;
    using namespace std;

    template <typename T_>
    bool SLAMProc_<T_>::canCompute() const {
      return BaseType::canCompute() && _local_aligner != nullptr;
    }

    template <typename T_>
    bool SLAMProc_<T_>::checkCompute() const {
      bool is_gpu = false, is_cpu = false;
      auto check = [&](const auto& a) {
        if (a) { is_gpu |= a->isGPU(); is_cpu |= !a->isGPU(); }
      };
      check(_odom_aligner);
      check(_local_aligner);
      check(_loop_aligner);
      return !(is_cpu && is_gpu);
    }

    template <typename T_>
    bool SLAMProc_<T_>::isGPU() const {
      if (_local_aligner)
        return _local_aligner->isGPU();
      return BaseType::isGPU();
    }

    template <typename T_>
    void SLAMProc_<T_>::reset() {
      double ts = _floating_frame ? _floating_frame->ts : 0; // [claudio] double reset: floating already gone
      _loop_tainted.clear();
      BaseType::reset();
      stat_loop_spatial = 0;
      stat_loop_arm_skip = 0;
      stat_loop_desc2floating = 0;
      stat_loop_desc_consensus = 0;
      stat_loop_ICP_floating = 0;
      stat_loop_ICP_KF = 0;
      stat_loop_ICP_consensus = 0;
      stat_loop_ICP_OK = 0;
      n_voxels_total = 0;
      if (_descriptor_matcher)
        _descriptor_matcher->clear();
      _status=Init;
      auto mop=param_mop.constValue();
      if (mop)
        mop->reset();
      pushEvent(std::make_shared<EventReset>(ts));
      pushEvent(std::make_shared<EventFrameProcessed>(Init, 0,0,0,0,0,0,ts));
    }

    template <typename T_>
    void SLAMProc_<T_>::syncParams() {
      if (!_param_changed)
        return;
      BaseType::syncParams();

      // {{inlier_ratio, score, coverage, overlap}, chi2_spatial, min_hops, max_hops, slack}
      _slam_params.relocalize_thresholds = {{param_relocalize_min_inliers_ratio.constValue(),
                                             0,
                                             param_relocalize_min_coverage.constValue(),
                                             param_relocalize_min_overlap.constValue()},
                                            param_relocalize_max_chi2.constValue(),
                                            -1,
                                            param_relocalize_max_hops.constValue(),
                                            param_relocalize_slack.constValue()};

      _slam_params.loop_thresholds       = {{param_loop_min_inliers_ratio.constValue(),
                                             0,
                                             param_loop_min_coverage.constValue(),
                                             param_loop_min_overlap.constValue()},
                                            param_loop_max_chi2.constValue(),
                                            param_loop_min_hops.constValue(),
                                            -1,
                                            param_loop_slack.constValue()};

      _slam_params.factor_thresholds     = {{param_factor_min_inliers_ratio.constValue(),
                                             0,
                                             param_factor_min_coverage.constValue(),
                                             param_factor_min_overlap.constValue()},
                                            param_factor_max_chi2.constValue(),
                                            -1,
                                            -1,
                                            param_factor_slack.constValue()};

      // loop kf-kf factor: own thresholds plus the degeneracy gate.
      // odometry and reloc factors keep the plain ones
      _slam_params.loop_factor_thresholds = _slam_params.factor_thresholds;
      _slam_params.loop_factor_thresholds.min_inlier_ratio     = param_loop_factor_min_inliers_ratio.constValue();
      _slam_params.loop_factor_thresholds.min_score            = 0;
      _slam_params.loop_factor_thresholds.min_coverage         = param_loop_factor_min_coverage.constValue();
      _slam_params.loop_factor_thresholds.min_overlap          = param_loop_factor_min_overlap.constValue();
      _slam_params.loop_factor_thresholds.min_trans_info       = param_loop_factor_min_trans_info.constValue();
      // [claudio] score gates are on the normalized score only
      _slam_params.relocalize_thresholds.min_nscore  = param_relocalize_min_nscore.constValue();
      _slam_params.loop_thresholds.min_nscore        = param_loop_min_nscore.constValue();
      _slam_params.factor_thresholds.min_nscore      = param_factor_min_nscore.constValue();
      _slam_params.loop_factor_thresholds.min_nscore = param_loop_factor_min_nscore.constValue();
      _slam_params.loop_factor_thresholds.min_rot_lambda_ratio = param_loop_factor_min_rot_lambda_ratio.constValue();
      
      _slam_params.loop_max_orientation_rad             = param_loop_max_orientation_deg.constValue() * float(M_PI / 180.);
      _slam_params.loop_consensus_max_orientation_rad   = param_loop_consensus_max_orientation_deg.constValue() * float(M_PI / 180.);
      _slam_params.loop_consensus_max_translation       = param_loop_consensus_max_translation.constValue();
      _slam_params.loop_icp_consensus_max_orientation_rad   = param_loop_icp_consensus_max_orientation_deg.constValue() * float(M_PI / 180.);
      _slam_params.loop_icp_consensus_max_translation       = param_loop_icp_consensus_max_translation.constValue();
      _slam_params.loop_icp_consensus_arm_ratio           = param_loop_icp_consensus_arm_ratio.constValue();
      _slam_params.covariance_propagate_trans_cond_diag = param_covariance_propagate_trans_cond_diag.constValue();
      _slam_params.covariance_propagate_rot_cond_diag   = param_covariance_propagate_rot_cond_diag.constValue();
      _local_aligner = param_local_aligner.constValue();
      _loop_aligner  = param_loop_aligner.constValue();

    }

    template <typename T_>
    void SLAMProc_<T_>::filterSpatially(std::unordered_map<int, Match>& candidates,
                                       std::vector<int>& allowed_refs,
                                       const MatchThresholds& thresholds) {
      candidates.clear();
      allowed_refs.reserve(_map->frames().size());
      for (auto& [ref, frame_base] : _map->frames()) {
        auto frame = static_pointer_cast<Frame>(frame_base);
        if (frame == _keyframe)
          continue;
        Match m(_floating_frame, frame);
        m.initFromGraph();
        m.filter(thresholds, _odom_aligner->getPoseHessian().inverse());
        if (m.result != MatchOk)
          continue;
        candidates[ref] = m;
        allowed_refs.push_back(ref);
      }
    }
    
    template <typename T_>
    void SLAMProc_<T_>::printLoopStats(std::ostream& os) {
      os << "LOOP_STATS| "
         << " arm_skp: " << stat_loop_arm_skip
         << " chi_spt: " << stat_loop_spatial
         << " dsc_flt: " << stat_loop_desc2floating
         << " dsc_cns: " << stat_loop_desc_consensus
         << " icp_flt: " << stat_loop_ICP_floating
         << " icp_KF:  " << stat_loop_ICP_KF
         << " icp_cns: " << stat_loop_ICP_consensus
         << " icp_OK:  " << stat_loop_ICP_OK
         << endl;          
    }

    template <typename T_>
    void SLAMProc_<T_>::onKeyframeChanged(const FramePtr& prev) {
      _loop_tainted.clear();
      using VPoint=typename Tree_<NodeType>::VPoint;
      auto mop = param_mop.constValue();
      if (mop) {
        if (prev) {
          auto n_new_voxels=mop->closeFrame(prev, _keyframe);
          n_voxels_total+=n_new_voxels;
          auto tree_gen= param_tree_gen.constValue();
          std::vector<VPoint> vpoints;
          if (! tree_gen)
            throw std::runtime_error ("mop requires a tree gen");
          std::vector<PointType> points;
          Voxel::convertTo(points, *prev->voxels, prev->ts);
          std::shared_ptr<TreeBaseType> tree_cpu=tree_gen->makeTree(points);
          if (tree_cpu) {
            vpoints=tree_cpu->extractVPoints();
            prev->tree=Tree_toCompute(tree_cpu, isGPU());
            pushEvent(std::make_shared<EventFrameAdded>(prev->ts,
                                                        prev->frame_count,
                                                        -1,
                                                        prev->pose_in_world,
                                                        vpoints,
                                                        FrameAddedMop,
                                                        VectorType::Zero()));
          }
        }
      }
    } 

    template <typename T_>
    void SLAMProc_<T_>::onCloudAdded(const IsometryType& pose_in_kf) {
      auto mop = param_mop.constValue();
      if (mop) {
        mop->addFrame(_floating_frame, pose_in_kf);
      }
    }

    template <typename T_>
    void SLAMProc_<T_>::_onDone() {
      auto mop = param_mop.constValue();
      if (mop) {
        mop->addFrame(nullptr, IsometryType::Identity());
      }
      BaseType::_onDone();
    }

    
  } // namespace slam
} // namespace kd_slam
