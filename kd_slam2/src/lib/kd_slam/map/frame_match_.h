#pragma once
#include "kd_slam/map/map_.h"

namespace kd_slam {
  namespace slam {

    template <typename Node_>
    struct FrameMatch_ {
      using MapType     = map::Map_<Node_>;
      using Scalar        = typename MapType::Scalar;
      using IsometryType  = typename MapType::IsometryType;
      using PoseHessianType = typename MapType::PoseHessianType;
      using PerturbationPoseType = typename MapType::PerturbationPoseType;
      using ICPStats      = typename MapType::ICPStats;
      using AlignerBase   = typename MapType::AlignerBase;
      using FramePtr      = typename MapType::FramePtr;

      using Thresholds = MatchThresholds;

      FrameMatch_(FramePtr fixed  = nullptr,
                 FramePtr moving = nullptr,
                 const IsometryType& p = IsometryType::Identity());

      MatchLabelResult result;
      FramePtr         fixed_frame;
      FramePtr         moving_frame;
      IsometryType     pose          = IsometryType::Identity();
      Scalar           inlier_ratio  = 0;
      Scalar           score         = 0;
      Scalar           nscore        = -1; // [claudio] -1 = not available (no inlier-only round)
      Scalar           coverage      = 0;
      Scalar           overlap      = 0;
      Scalar           lambda_t_ratio = -1; // degeneracy, from the aligner hessian
      Scalar           lambda_r_ratio = -1;
      Scalar           trans_lambda_min = 0;
      Scalar           chi2_spatial  = std::numeric_limits<Scalar>::max();
      Scalar           desc_distance = -1;
      int              hops          = 0;
      ICPStats         stats;
      PoseHessianType  omega         = PoseHessianType::Zero();
      inline Scalar    transInfo() const {
        auto inl=stats.num_fixed_inliers;
        return inl? trans_lambda_min/inl: 0;
      }

      std::ostream& print(std::ostream& os) const;
      friend std::ostream& operator<<(std::ostream& os, const FrameMatch_& m) { return m.print(os); }

      void initFromGraph();
      void initFromDescriptors(int fixed_canon = 0, int moving_canon = 0);
      IsometryType poseFromGraph() const;
      IsometryType poseFromDescriptors(int fixed_canon = 0, int moving_canon = 0) const;
      void filter(const Thresholds& th, const PoseHessianType& sigma_current = PoseHessianType::Zero());
      void rematch(AlignerBase& aligner,
                   const Thresholds& th,
                   KDFactorType ft,
                   bool stats_mode=false);

      PerturbationPoseType poseEigenvalues() const;
      Eigen::Matrix<Scalar, 2, 1> poseEigenvaluesRatio() const;
      static Eigen::Matrix<Scalar, 2, 1> eigenvaluesRatio(const PoseHessianType& H);
      static Scalar transMinEigenvalue(const PoseHessianType& H);
      // [claudio] (I/N)*(1 - chi2_k/(I*tau)), tau = inlier-only kernel threshold.
      // valid only if the last ICP round was inlier-only, -1 otherwise
      Scalar nScore(const AlignerBase& aligner, bool stats_mode, int retval) const;
    };

  } // namespace slam
} // namespace kd_slam
