#pragma once
#include <Eigen/Core>
#include <cmath>

namespace kd_slam {

  struct AlignThresholds {
    using Scalar=float;
    Scalar min_inlier_ratio = 0.8f;
    Scalar min_score        = 0.1f;
    Scalar min_coverage     = 0;    // 0 = off
    Scalar min_overlap      = 0.0f;
    Scalar min_trans_info         = 0;  // degeneracy: lambda_min(H_tt)/inliers, 0 = off
    Scalar min_rot_lambda_ratio   = 0;  // degeneracy, 0 = off (3D only)
    Scalar min_nscore             = 0;  // [claudio] normalized score in [0,1], 0 = off; needs an inlier-only ICP round
  };

  struct MatchThresholds : public AlignThresholds {
    using Scalar = AlignThresholds::Scalar;
    Scalar max_chi2_spatial = 30.f;
    int    min_hops         = -1;   // -1 = no lower bound
    int    max_hops         = -1;   // -1 = no upper bound
    Scalar slack            = 1.5f;
  };

  enum KDFactorType {
    Odometry,
    Relocalize,
    Loop,
    ICPMultiView,
    CTICPMultiView,
    IFTracking
  };

  static constexpr const char* KDFactorTypeStr[] = {
    "Odometry",
    "Relocalize",
    "Loop",
    "ICPMultiView",
    "CTICPMultiView",
    "IFracking"
  };
    
  enum KDStatus {
    Init,
    Tracking,
    Relocalized,
    Lost,
    MapDoctor,
    ICPBundling,
    CTICPBundling,
    Ready
  };

  static constexpr const char* KDStatusStr[] = {
    "Init",
    "Tracking",
    "Relocalizing",
    "Lost",
    "MapDoctor",
    "ICPBundling",
    "CTICPBundling",
    "Ready"
  };
    
  enum MatchLabelResult {
    MatchOk,
    MatchFailChi2Spatial,
    MatchFailHops,
    MatchFailCoverage,
    MatchFailOverlap,
    MatchFailInlierRatio,
    MatchFailScore,
    MatchFailFinite,
    MatchFailDegenerate,
    MatchDescriptorFail,
    MatchLoopConsensusFail,
    MatchLoopGraphFail,
    MatchLoopICPFloatFail,
    MatchLoopICPKFFail,
    MatchLoopICPConsensusFail,
    MatchLoopDegenerate,
    MatchUndetermined
  };

  static constexpr const char* MatchLabelResultStr[] = {
    "MatchOk",
    "MatchFailChi2Spatial",
    "MatchFailHops",
    "MatchFailCoverage",
    "MatchFailOverlap",
    "MatchFailInlierRatio",
    "MatchFailScore",
    "MatchFailFinite",
    "MatchFailDegenerate",
    "MatchDescriptorFail",
    "MatchLoopConsensusFail",
    "MatchLoopGraphFail",
    "MatchLoopICPFloatFail",
    "MatchLoopICPKFFail",
    "MatchLoopICPConsensusFail",
    "MatchLoopDegenerate",
    "MatchUndetermined"
  };

  struct LoopMatch {
    using Scalar=float;
    int ref=-1;
    Scalar chi2_spatial=-1;
    Scalar descriptor_distance=-1;
    Scalar rotation_delta=-1;
    Scalar translation_delta=-1;
    Scalar score=-1;
    Scalar nscore=-1;
    Scalar coverage=-1;
    Scalar overlap=-1;
    Scalar inlier_ratio=-1;
    Scalar lambda_t=-1;
    Scalar info_t=-1;     // lambda_min(H_tt)/inliers
    Scalar lambda_r=-1;
    MatchLabelResult match_result=MatchUndetermined;
  };

}
