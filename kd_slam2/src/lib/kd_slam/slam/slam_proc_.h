#pragma once
#include "kd_slam/map/frame_match_.h"
#include "../optimizer/optimizer_proc_.h"
#include "../tracker/tracker_proc_.h"
#include "kd_slam/mop/mop_base_.h"

namespace kd_slam {
  namespace slam {
    using namespace kd_slam::icp;
    using namespace kd_slam::frame;
    using namespace kd_slam::utils;
    using namespace kd_slam::event;
    using namespace kd_slam::map;

    template <typename T_>
    struct SLAMProc_ : public T_ {

      using BaseType = T_;
      using MapType  = typename BaseType::MapType;

      using typename BaseType::NodeType;
      using typename BaseType::Scalar;
      using typename BaseType::IsometryType;
      using typename BaseType::PoseHessianType;
      using typename BaseType::ICPStats;
      using typename BaseType::AlignerBase;
      using typename BaseType::TreeBaseType;
      using typename BaseType::FramePayloadPtr;  // [claudio/gg]
      using typename BaseType::DescriptorType;
      using typename BaseType::DescriptorExtractor;
      using typename BaseType::DescriptorMatcher;
      using typename BaseType::Frame;
      using typename BaseType::FramePtr;
      using typename BaseType::VelocityVectorType;
      using typename BaseType::GeometryTraits;
      using typename BaseType::VectorType;
      using typename BaseType::SolverVariableType;
      using typename BaseType::SolverPGOFactorType;
      using typename BaseType::SolverVelocityVariableType;
      using typename BaseType::SolverVelocityPriorFactorType;

      using typename BaseType::PGOFactor;
      using typename BaseType::PGOFactorPtr;
      using typename BaseType::ICPType;
      using typename BaseType::CTICPType;
      using typename BaseType::MultiViewCTICPFactor;
      using typename BaseType::MultiViewCTICPFactorPtr;
      using typename BaseType::SolverVelocityPriorFactor;
      using typename BaseType::EventFrameAdded;
      using typename BaseType::EventOdometry;
      using typename BaseType::EventVelocity;

      using PointType = typename NodeType::PointType;
      
      using EventKeyframeAdded = EventKeyframeAdded_<NodeType>;
      using EventFactorAdded   = EventFactorAdded_<NodeType>;
      using EventPGOOptimized  = EventPGOOptimized_<NodeType>;
      static constexpr bool HasGravity    = BaseType::HasGravity;
      using Voxel=kd_slam::Voxel_<typename NodeType::Traits>;


      void addFrame(const FramePayloadPtr& src) override;
      void reset()        override;
      bool canCompute()   const override;
      bool checkCompute() const override;
      bool isGPU()        const override;
      void syncParams()   override;
      
      // [cl/gg] li pacchi de soje pe'r match, fatti ar volo dai PARAM
      MatchThresholds relocalizeThresholds() const;
      MatchThresholds loopThresholds() const;
      MatchThresholds factorThresholds() const;
      MatchThresholds loopFactorThresholds() const;

      PARAM(srrg2_core::PropertyFloat, relocalize_max_chi2,          "max chi2 to accept relocalization",             2.f, &_param_changed);
      PARAM(srrg2_core::PropertyInt,   relocalize_max_hops,          "max BFS hops for relocalization (-1=no limit)",  40,   &_param_changed);
      PARAM(srrg2_core::PropertyFloat, relocalize_min_inliers_ratio, "min inlier ratio to accept relocalization",      0.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, relocalize_min_nscore,        "min normalized relocalization score [0,1]",      0.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, relocalize_slack,             "covariance slack for chi2 test",                 .5f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, relocalize_min_overlap,       "min overlap to relocalize onto an existing kf", 0.2, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, relocalize_min_coverage,      "min coverage to relocalize onto an existing kf (0=off)", 0.0, &_param_changed);
      
      PARAM(srrg2_core::PropertyFloat, loop_max_chi2,                "max chi2 for loop closure candidate",           2.f, &_param_changed);
      PARAM(srrg2_core::PropertyInt,   loop_min_hops,                "min BFS hops to consider loop closure",          40,   &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_consensus_max_orientation_deg,     "max orientation in the descriptor consensus [deg]",              15.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_consensus_max_translation,     "max translation in the descriptor consensus [m]", 1.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_icp_consensus_max_orientation_deg,     "max orientation in the icp consensus [deg]",              2.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_icp_consensus_max_translation,     "max translation in the icp consensus [m]", 0.1f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_icp_consensus_arm_ratio,     "ratio between max translation and arm for loop closure", 10.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_max_orientation_deg,     "max orientation discrepancy [deg]",              20.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_min_inliers_ratio,       "min inlier ratio for loop closure",              0.5f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_min_nscore,              "min normalized score for loop closure [0,1]",    0.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_slack,                   "covariance slack for loop chi2 test",            1.0f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_min_overlap,             "min overlap between floating frame and match kf",                      0.3, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_min_coverage,            "min coverage between floating frame and match kf (0=off)",             0.0, &_param_changed);
      // loop kf-kf factor (2nd icp of the loop), stricter than the odometry factor
      PARAM(srrg2_core::PropertyFloat, loop_factor_min_inliers_ratio,    "min inlier ratio for the loop factor",                  0.5f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_factor_min_nscore,           "min normalized score for the loop factor [0,1]",       0.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_factor_min_overlap,          "min overlap for the loop factor",                      0.4f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_factor_min_coverage,         "min coverage for the loop factor (0=off)",             0.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_factor_min_trans_info,       "min lambda_min(H_t)/inliers for the loop factor (0=off)", 0.1f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, loop_factor_min_rot_lambda_ratio, "min rotational lambda ratio for the loop factor (0=off)", 0.1f, &_param_changed);
      
      PARAM(srrg2_core::PropertyFloat, factor_max_chi2,              "max chi2 for factor creation",                  100.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, factor_min_inliers_ratio,     "min inlier ratio for factor creation",           0.1f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, factor_min_nscore,            "min normalized score for factor creation [0,1]", 0.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, factor_min_overlap,           "min overlap for factor creation",                0.1f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, factor_min_coverage,          "min coverage for factor creation (0=off)",       0.f, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, factor_slack,                 "covariance slack for factor chi2 test",          0.5f, &_param_changed);
      PARAM(srrg2_core::PropertyBool,  use_gravity,                  "inject gravity factors from the motion model",   false, &_param_changed);
      PARAM(srrg2_core::PropertyFloat, covariance_propagate_trans_cond_diag, "translational condition number diagonal", 0.05f,  &_param_changed);
      PARAM(srrg2_core::PropertyFloat, covariance_propagate_rot_cond_diag,   "rotational condition number diagonal",   0.001f, &_param_changed);
      PARAM(srrg2_core::PropertyConfigurable_<AlignerBase>, local_aligner, "local aligner",        nullptr, &_param_changed);
      PARAM(srrg2_core::PropertyConfigurable_<AlignerBase>, loop_aligner,  "loop closure aligner", nullptr, &_param_changed);

      using MopType = kd_slam::mop::MopBase_<NodeType>;
      PARAM(srrg2_core::PropertyConfigurable_<MopType>, mop, "dynamics remover (optional)", nullptr, nullptr);

      using GeneratorType = kd_slam::TreeGenerator_<NodeType>;
      PARAM(srrg2_core::PropertyConfigurable_<GeneratorType>, tree_gen, "dynamic tree generator (optional, goes with mop)", nullptr, nullptr);
      
      DescriptorMatcher& descriptorMatcher() { return *_descriptor_matcher; }
      void printLoopStats(std::ostream& os);
    protected:
      void _onDone() override;
      
      using BaseType::poseGlobal;
      using BaseType::frameCount;
      using BaseType::makeFrame;
      using BaseType::shouldSwitchKeyframe;
      using BaseType::_map;
      using BaseType::pushEvent;
      using BaseType::factorGraph;
      using BaseType::saveFrames;
      using BaseType::restoreFrames;
      using BaseType::pushFrameEvents;
      using BaseType::pushFactorUpdateEvents;
      using BaseType::pushFactorEvents;
      using BaseType::pushOptimizeEvent;
      using BaseType::pushFrameProcessedEvent;
      using BaseType::applyKFVelocities;
      using BaseType::optimize;
      using BaseType::sync;
      using BaseType::_solver;
      using BaseType::_need_optimize;
      using BaseType::_pending_chi2;
      using BaseType::_keyframe;
      using BaseType::_floating_frame;
      using BaseType::_pose_in_kf;
      using BaseType::_status;
      using BaseType::_frame_idx;
      using BaseType::_param_changed;
      using BaseType::_odom_aligner;
      using BaseType::_descriptor_matcher;
      using BaseType::_motion_model;
      using BaseType::_t_align;
      using Match = FrameMatch_<NodeType>;
      void propagateCovarianceAndDistance();
      bool addFactor(PGOFactorPtr f);
      void addKeyframe();
      void filterSpatially(std::unordered_map<int, Match>& candidates,
                           std::vector<int>& allowed_refs,
                           const MatchThresholds& thresholds);
      void onKeyframeChanged(const FramePtr& prev);
      void onCloudAdded(const IsometryType& pose_in_kf);
      bool relocalize(const MatchThresholds& thresholds);
      PGOFactorPtr seekLoops();
      PGOFactorPtr makeFactor(FramePtr& from,
                              FramePtr& to,
                              KDFactorType ft,
                              bool force = false,
                              const IsometryType& prior_ref=IsometryType::Identity(),
                              const IsometryType& prior_z=IsometryType::Identity(),
                              const PoseHessianType& prior_omega=PoseHessianType::Zero());
      
      PGOFactorPtr makeFactor(const Match& match,
                              KDFactorType ft);

      std::shared_ptr<AlignerBase> _local_aligner = nullptr;
      std::shared_ptr<AlignerBase> _loop_aligner  = nullptr;
      std::set<int> _loop_tainted;
      // temporaries to show monitor loop closure and descriptor path
      int stat_loop_spatial = 0;
      int stat_loop_arm_skip = 0;
      int stat_loop_desc2floating = 0;
      int stat_loop_desc_consensus = 0;
      int stat_loop_ICP_floating = 0;
      int stat_loop_ICP_KF = 0;
      int stat_loop_ICP_consensus = 0;
      int stat_loop_ICP_OK = 0;
      int n_voxels_total = 0;
      
    };

    template <typename Node_>
    using SLAM_ = SLAMProc_<OptimizerProc_<TrackerProc_<MapOwner_<Node_>>>>;

  } // namespace slam
} // namespace kd_slam
