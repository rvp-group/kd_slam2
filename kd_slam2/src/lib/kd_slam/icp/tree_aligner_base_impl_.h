#pragma once
#include "tree_aligner_base_.h"
#include <fstream>
#include <iostream>
#include <numeric>

namespace kd_slam {
  namespace icp {

    template <typename Node_>
    void TreeAlignerBase_<Node_>::syncParams() {
      if (! _log_stream && !param_log_file.constValue().empty()){
        _log_stream.reset(new std::ofstream(param_log_file.constValue()));
      }
      if (_log_stream && param_log_file.constValue().empty()){
        _log_stream.reset();
      }
    }

    template <typename Node_>
    int TreeAlignerBase_<Node_>::compute(bool stats_mode) {
      syncParams();

      int  outlier_iter = stats_mode ? 0 : param_max_iterations.constValue();
      int  inlier_iter  = stats_mode ? 1 : param_inlier_only_max_iterations.constValue();
      stats_log.clear();
      stats_log.reserve(outlier_iter+inlier_iter);
      saveStartState();

      int iter=0;
      for (int k=0; k<outlier_iter; ++k, ++iter) {
        bool result = oneRound(false, false);
        stats_log.push_back(stats);
        if (!result)
          return -iter;
        if (param_term_crit.constValue() && param_term_crit->hasToStop(stats, iter) )
          break;
      }
      for (int k=0; k<inlier_iter; ++k, ++iter) {
        bool result = oneRound(stats_mode, true);
        stats_log.push_back(stats);
        if (!result)
          return -iter;
        if (param_term_crit.constValue() && param_term_crit->hasToStop(stats, iter) )
          break;
      }
      updateFixedInliers();
      stats.num_fixed_inliers=_num_fixed_inliers;
      return iter;
    }

    template <typename Node_>
    void TreeAlignerBase_<Node_>::dumpIterationLog() {
      if (!_log_stream)
        return;
      *_log_stream << iterationLogHeader() << std::endl;
      for (size_t i=0; i<stats_log.size(); ++i)
        *_log_stream << "  iter: " << i << " stats: " << stats_log[i] << std::endl;
    }

    template <typename Node_>
    void TreeAlignerBase_<Node_>::updateFixedInliers() {
      movingLeavesStats();
      if (!_fixed_inliers_updated) {
        if (_fixed) {
          _fixed_inliers.resize(_fixed->_num_nodes);
          std::fill(_fixed_inliers.begin(), _fixed_inliers.end(), 0);
          for (auto& s: _moving_leaves_stats) {
            if(s.fixed_match_idx<0)
              continue;
            if(s.num_inliers)
              _fixed_inliers[s.fixed_match_idx]=true;
          }
          _num_fixed_inliers=std::accumulate(_fixed_inliers.begin(), _fixed_inliers.end(), 0);
        }
      }
      _fixed_inliers_updated=true;
    }

    template <typename Node_>
    void TreeAlignerBase_<Node_>::posePriorBuildQuadraticForm() {
      if (_pose_prior_info==PoseHessianType::Zero()) {
        _pose_prior_H.setZero();
        _pose_prior_b.setZero();
        return;
      }
      IsometryType ZXi=(_pose_prior_X_ref*_pose_prior_Z).inverse();
      PerturbationPoseType e = NodeType::Traits::GeometryTraits::poseToPoseError(ZXi,getX());
      PoseHessianType J = NodeType::Traits::GeometryTraits::dPoseToPoseError(ZXi,getX());
      _pose_prior_H=J.transpose()*_pose_prior_info*J;
      _pose_prior_b=J.transpose()*_pose_prior_info*e;
    }

  }
}
