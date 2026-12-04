#pragma once
#include "icp_stats_.h"
#include "srrg_config/configurable.h"
#include "srrg_config/property_configurable.h"
#include <functional>
#include "kd_slam/tree/tree_.h"
#include <ostream>
#include <memory>
#include <vector>
#include <unordered_map>

namespace kd_slam {
  namespace icp {

    template <typename Scalar_>
    struct ICPParams_{
      using Scalar=Scalar_;
      Scalar kernel_threshold=0.1;
      Scalar damping=1;
      Scalar max_error=1;
      Scalar min_normal_cos=cos(25./180.*M_PI);
      int min_good_measurements=10;
      Scalar inlier_only_kernel_threshold=0.1;
      Scalar mean_distance_min=0.2;
      Scalar mean_distance_max=2;
      Scalar mean_distance_gain=0.05;
    };

    enum AlignerType {AlignerICP, AlignerCTICP};

    template <typename Node_>
    struct TreeAlignerBase_ : public srrg2_core::Configurable {
      using NodeType        = Node_;
      using Scalar          = typename NodeType::Scalar;
      using TreeBaseType    = Tree_<NodeType>;
      using Stats           = ICPStats_<Scalar>;
      static constexpr int Dim   = Node_::Dim;
      static constexpr int PPDim = Dim * (Dim + 1) / 2;
      using IsometryType    = Eigen::Transform<Scalar, Dim, Eigen::Isometry>;
      using PoseHessianType = Eigen::Matrix<Scalar, PPDim, PPDim>;
      using VelocityVectorType = typename NodeType::Traits::GeometryTraits::VelocityVectorType;
      using PerturbationPoseType = typename NodeType::Traits::GeometryTraits::PerturbationPoseType;
      using TerminationCriteria = ICPTerminationCriteriaBase_<Scalar>;
      
      PARAM(srrg2_core::PropertyFloat, kernel_threshold,      "chi2 kernel threshold",         0.025f,                      &_params_changed);
      PARAM(srrg2_core::PropertyFloat, damping,               "linear system damping",         1.0f,                      &_params_changed);
      PARAM(srrg2_core::PropertyFloat, max_error,             "max point-to-plane error",      1.0f,                      &_params_changed);
      PARAM(srrg2_core::PropertyFloat, min_normal_cos,        "min cosine of normal angle",    0.7f,                      &_params_changed);
      PARAM(srrg2_core::PropertyInt,   min_good_measurements, "min inliers to accept a round", 10,                        &_params_changed);
      PARAM(srrg2_core::PropertyInt,   max_iterations,        "max ICP iterations",            20,                        &_params_changed);
      PARAM(srrg2_core::PropertyString, log_file, "file where to dump aligner log", "", &_params_changed);
      PARAM(srrg2_core::PropertyFloat, mean_distance_min,      "offset for leaf_mean cutoff dynamic distance threshold",         1.0f,                      &_params_changed);
      PARAM(srrg2_core::PropertyFloat, mean_distance_max,      "upper bound for mean cutoff",         1.0f,                      &_params_changed);
      PARAM(srrg2_core::PropertyFloat, mean_distance_gain,     "slope of the dynamic mean cutoff",    0.0f,                      &_params_changed);

      PARAM(srrg2_core::PropertyFloat, inlier_only_kernel_threshold,      "chi2 kernel threshold for the ",         0.025f,                      &_params_changed);

      PARAM(srrg2_core::PropertyInt, inlier_only_max_iterations,      "max iterations in inlier only mode ",         2,                      &_params_changed);

      PARAM(srrg2_core::PropertyConfigurable_<TerminationCriteria>, term_crit, "termination criteria",  nullptr, &_params_changed);

      const TreeBaseType* _fixed  = nullptr;
      const TreeBaseType* _moving = nullptr;

      virtual void setFixed (const TreeBaseType& fixed)  = 0;
      virtual void setMoving(const TreeBaseType& moving) = 0;
      virtual bool oneRound(bool disable_update=false, bool disable_outliers=false) = 0;
      virtual AlignerType alignerType() const = 0;
      struct FixedEntry {
        Stats stats;
        FixedEntry() {}
        const TreeBaseType* fixed_tree = nullptr;
      };
      using FixedEntryPtr = std::shared_ptr<FixedEntry>;
      
      template <int Dim, typename State_>
      struct FixedEntry_ : public FixedEntry {
        using HessianType = Eigen::Matrix<Scalar, Dim, Dim>;
        using CoefficientType = Eigen::Matrix<Scalar, Dim, 1>;
        using State = State_;
        using ThisType = FixedEntry_<Dim, State>;
        HessianType H=HessianType::Zero();
        CoefficientType b=CoefficientType::Zero();
        State fixed_state;
        using FixedEntry::stats;
      };

      virtual FixedEntryPtr makeFixedEntry(const TreeBaseType& tree, const IsometryType& iso) = 0;
      virtual void syncParams();

      // ---- pose state interface -------------------------------------------
      virtual IsometryType    getX()                        const = 0;
      virtual void            setX(const IsometryType& X)        = 0;
      virtual void            setFixedX(const IsometryType& X)   = 0;
      virtual PoseHessianType getPoseHessian()              const = 0;

      // ---- keyframe hook --------------------------------------------------
      virtual VelocityVectorType velocities() const { return VelocityVectorType::Zero(); }
      virtual void setVelocities(const VelocityVectorType& v ) {}
      virtual void resetMovingState() {}
      virtual void buildQuadraticForm(bool disable_outliers=false) = 0;
      virtual void buildQuadraticForm(FixedEntry& fixed, bool disable_outliers=false) {}
      virtual void saveStartState() = 0;
      
      int compute(bool stats_mode=false);

      virtual bool isGPU() const = 0;
      virtual ~TreeAlignerBase_() = default;
      virtual std::string iterationLogHeader() const = 0;
      void dumpIterationLog();

      void setPosePrior(const IsometryType& X_ref=IsometryType::Identity(),
                        const IsometryType& Z=IsometryType::Identity(),
                        const PoseHessianType& info=PoseHessianType::Zero()){
        _pose_prior_X_ref=X_ref;
        _pose_prior_Z=Z;
        _pose_prior_info=info;
      }
      Stats stats;
      std::vector<Stats> stats_log;
      std::unordered_map<int, FixedEntryPtr> _fixed_forest;
      std::unique_ptr<std::ostream>& logStream() {return _log_stream;}

      const std::vector<Stats>& movingLeavesStats() {
        _num_fixed_inliers=0;
        if (! _moving_leaves_stats_updated) {
          updateMovingLeavesStats();
          _moving_leaves_stats_updated=true;
          _fixed_inliers_updated=false;
        }
        return _moving_leaves_stats;
      }
   protected:
      bool _moving_leaves_stats_updated=false;
      std::vector<Stats> _moving_leaves_stats;
      
      bool _fixed_inliers_updated=false;
      std::vector<uint8_t>  _fixed_inliers;
      
      void updateFixedInliers();
      int _num_fixed_inliers=0;
      virtual void updateMovingLeavesStats() {}
      
      void posePriorBuildQuadraticForm();
      bool _params_changed = true;
      mutable std::unique_ptr<std::ostream> _log_stream;
      IsometryType _pose_prior_X_ref=IsometryType::Identity();
      IsometryType _pose_prior_Z=IsometryType::Identity();
      PoseHessianType _pose_prior_info=PoseHessianType::Zero();
      PoseHessianType _pose_prior_H=PoseHessianType::Zero();
      PerturbationPoseType _pose_prior_b=PerturbationPoseType::Zero();
    };
  }
}
