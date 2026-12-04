#pragma once
#include "frame_match_.h"
#include "map_align_utils_.h"
#include <Eigen/Eigenvalues>
#include <stdexcept>

namespace kd_slam {
  namespace slam {
    using namespace kd_slam::frame;

    template <typename Node_>
    FrameMatch_<Node_>::FrameMatch_(FramePtr fixed,
                                    FramePtr moving,
                                    const IsometryType& p):
      result(MatchUndetermined),
      fixed_frame(fixed),
      moving_frame(moving),
      pose(p),
      hops(moving ? moving->hops_from_root : 0)
    {}

    template <typename Node_>
    typename FrameMatch_<Node_>::IsometryType
    FrameMatch_<Node_>::poseFromDescriptors( int fixed_canon, int moving_canon) const {
      IsometryType p_fixed  = fixed_frame->descriptor.remap(fixed_canon).toPose();
      IsometryType p_moving = moving_frame->descriptor.remap(moving_canon).toPose();
      return p_fixed * p_moving.inverse();  // T_{moving_in_fixed}
    }

    template <typename Node_>
    typename FrameMatch_<Node_>::IsometryType
    FrameMatch_<Node_>::poseFromGraph() const {
      return fixed_frame->pose_in_world.inverse() * moving_frame->pose_in_world;
    }

    template <typename Node_>
    void FrameMatch_<Node_>::initFromDescriptors(int fixed_canon, int moving_canon){
      pose=poseFromDescriptors(fixed_canon, moving_canon);
    }

    template <typename Node_>
    void FrameMatch_<Node_>::initFromGraph(){
      pose = fixed_frame->pose_in_world.inverse() * moving_frame->pose_in_world;
    }

    template <typename Node_>
    void FrameMatch_<Node_>::filter(const Thresholds& th, const PoseHessianType& sigma_current) {
      // hops check
      if (th.min_hops >= 0 && hops < th.min_hops) { result = MatchFailHops; return; }
      if (th.max_hops >= 0 && hops > th.max_hops) { result = MatchFailHops; return; }

      // chi2 spatial check: compound cov of current frame (sigma_current) and candidate (BFS)
      // Sigma = Sigma_current_to_kf + Ad(current_to_candidate) * Sigma_kf_to_candidate * Ad^T
      using VectorType     = typename Node_::VectorType;
      using MatrixType     = PoseHessianType;
      using GeometryTraits = typename Node_::Traits::GeometryTraits;
      const IsometryType delta   = fixed_frame->pose_in_world.inverse() * moving_frame->pose_in_world;
      const VectorType delta_t=delta.translation();
      const VectorType slacked_t = applySlack(delta_t, th.slack);
      static constexpr int TDim = Node_::Dim;
      const MatrixType   Ad      = GeometryTraits::adjoint(delta);
      const MatrixType   Sigma   = sigma_current +
        Ad * moving_frame->marginal_covariance * Ad.transpose();
      const auto Omega_t = Sigma.template block<TDim,TDim>(0,0).inverse();
      chi2_spatial = slacked_t.transpose() * Omega_t * slacked_t;
      if (chi2_spatial > th.max_chi2_spatial) { result = MatchFailChi2Spatial; return; }

      result = MatchOk;
    }

    template <typename Node_>
    void FrameMatch_<Node_>::rematch(AlignerBase& aligner,
                                     const Thresholds& th,
                                     KDFactorType ft,
                                     bool stats_mode) {
      // ICP: keyframe fixed, root_frame moving, pose as initial guess
      int retval = alignFrames(aligner, fixed_frame, moving_frame, pose, ft, stats_mode);

      stats        = aligner.stats;
      nscore       = nScore(aligner, stats_mode, retval);
      if (th.min_nscore>0 && nscore<0)
        throw std::runtime_error("FrameMatch::rematch| min_nscore set but the aligner has no inlier-only round (inlier_only_max_iterations=0)");

      coverage = stats.coverage();
      overlap  = stats.overlap();
      inlier_ratio = stats.inlierRatio();
      score = stats.score();
      {
        auto lr=eigenvaluesRatio(aligner.getPoseHessian());
        lambda_t_ratio=lr(0);
        lambda_r_ratio=lr(1);
        trans_lambda_min=transMinEigenvalue(aligner.getPoseHessian());
      }

      if (inlier_ratio < th.min_inlier_ratio) {
        result = MatchFailInlierRatio;
      } else if (th.min_coverage>0 && coverage<th.min_coverage) { // [claudio] 0=off, coverage is -1 w/o fixed leaves
        result = MatchFailCoverage;
      } else if (overlap<th.min_overlap) {
        result = MatchFailOverlap;
      } else if (!std::isfinite(score) || score < th.min_score
                 || (th.min_nscore>0 && nscore < th.min_nscore)) {
        result = MatchFailScore;
      } else if(!aligner.getX().matrix().allFinite()) {
        result = MatchFailFinite;
      } else if (transInfo()<th.min_trans_info
                 || (Node_::Dim==3 && lambda_r_ratio<th.min_rot_lambda_ratio)) {
        result = MatchFailDegenerate;
      } else {
        result=MatchOk;
        pose  = aligner.getX();
        omega = aligner.getPoseHessian();
      }
      if (aligner.logStream()) {
        *aligner.logStream() << "MATCH_RESULT| " 
                             << " inlr: " << inlier_ratio
                             << " scr: " << score
                             << " nscr: " << nscore
                             << " cvr: " << coverage;
        *aligner.logStream() << "| " << MatchLabelResultStr[result] << endl;
      }
    }


    template <typename Node_>
    std::ostream& FrameMatch_<Node_>::print(std::ostream& os) const {
      os << "kf:" << (fixed_frame ? (int)fixed_frame->ref() : -1)
         << " res:" << MatchLabelResultStr[result]
         << " chs:" << std::fixed << std::setprecision(2) << chi2_spatial
         << " hop:" << hops
         << " chn:" << std::setprecision(3) << stats.chi2_kernelized / stats.num_inliers
         << " inl:" << std::setprecision(1) << inlier_ratio * 100.f << "%"
         << " des:" << std::setprecision(3) << desc_distance
         << " scr:" << std::setprecision(3) << score
         << " nscr:" << std::setprecision(3) << nscore
         << " cov:" << std::setprecision(3) << coverage;
      return os;
    }

    template <typename Node_>
    typename FrameMatch_<Node_>::Scalar
    FrameMatch_<Node_>::nScore(const AlignerBase& aligner, bool stats_mode, int retval) const {
      if (!stats_mode && aligner.param_inlier_only_max_iterations.constValue()<1)
        return -1;
      if (retval<=0 || !stats.num_inliers)
        return 0; // icp aborted, the match fails on its own
      const Scalar tau = aligner.param_inlier_only_kernel_threshold.constValue();
      const Scalar I   = stats.num_inliers;
      const Scalar n   = stats.inlierRatio() * (Scalar(1) - stats.chi2_kernelized / (I * tau));
      if (n < Scalar(-1e-4))
        throw std::runtime_error("FrameMatch::nScore| negative after an inlier-only round, outliers in chi2?");
      return std::max(n, Scalar(0));
    }

    // bona solo se er match e' ito bene
    template <typename Node_>
    Eigen::Matrix<typename FrameMatch_<Node_>::Scalar, 2, 1>
    FrameMatch_<Node_>::poseEigenvaluesRatio() const {
      return eigenvaluesRatio(omega);
    }

    // smallest eigenvalue of the translational block (information along the weakest direction)
    template <typename Node_>
    typename FrameMatch_<Node_>::Scalar
    FrameMatch_<Node_>::transMinEigenvalue(const PoseHessianType& H) {
      constexpr int TD=Node_::Dim;
      using MT=Eigen::Matrix<Scalar, TD, TD>;
      Eigen::SelfAdjointEigenSolver<MT> et(MT(H.template topLeftCorner<TD,TD>()));
      auto l=et.eigenvalues();
      if (! l.allFinite() || l(0)<0)
        return 0;
      return l(0);
    }

    // min/max eigenvalue ratio of the translational and rotational blocks
    template <typename Node_>
    Eigen::Matrix<typename FrameMatch_<Node_>::Scalar, 2, 1>
    FrameMatch_<Node_>::eigenvaluesRatio(const PoseHessianType& omega) {
      constexpr int N =PerturbationPoseType::RowsAtCompileTime;
      constexpr int TD=Node_::Dim;
      constexpr int RD=N-TD;
      using MT=Eigen::Matrix<Scalar, TD, TD>;
      using MR=Eigen::Matrix<Scalar, RD, RD>;

      Eigen::Matrix<Scalar, 2, 1> ret=Eigen::Matrix<Scalar, 2, 1>::Zero();

      Eigen::SelfAdjointEigenSolver<MT> et(MT(omega.template topLeftCorner<TD,TD>()));
      auto lambda_t=et.eigenvalues();
      if (! lambda_t.allFinite() || lambda_t(0)<0)
        return ret;
      
      Eigen::SelfAdjointEigenSolver<MR> er(MR(omega.template 
                                              bottomRightCorner<RD,RD>()));
      auto lambda_r=er.eigenvalues();
      if (! lambda_r.allFinite() || lambda_r(0)<0)
        return ret;

      ret(0)=lambda_t(0)/lambda_t(TD-1);
      ret(1)=lambda_r(0)/lambda_r(RD-1);
      return ret;
    }

  } // namespace slam
} // namespace kd_slam
