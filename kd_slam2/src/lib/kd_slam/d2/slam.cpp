#include "srrg_boss/serializable.h"
#include "slam.h"
#include "kd_slam/slam/slam_proc_impl_.h"
#include <iostream>
#include "srrg_solver/solver_core/instances.h"
#include "srrg_solver/variables_and_factors/types_2d/instances.h"
#include "srrg_solver/variables_and_factors/types_common/instances.h"
#include "srrg_solver/solver_core/internals/linear_solvers/instances.h"

#include <srrg_solver/solver_core/error_factor_impl.cpp>
#include <srrg_solver/solver_core/measurement_owner_impl.cpp>
#include "kd_slam/map/velocity_prior_factor_impl_.h"
#include "kd_slam/map/multiview_icp_factor_impl_.h"
#include "kd_slam/map/multiview_cticp_factor_impl_.h"
#include "kd_slam/bundler/bundler_proc_impl_.h"
#include "kd_slam/optimizer/optimizer_proc_impl_.h"
#include "kd_slam/motion_model/const_vel_motion_model_.h"
#include "kd_slam/motion_model/odometry_motion_model_.h"
#include "kd_slam/mop/mop_voxel_.h"
#include "kd_slam/mop/mop_projective_.h"

using namespace std;

namespace kd_slam{
  using namespace srrg2_solver;
  namespace map {
    template struct Map_<kd_slam::d2::NodeType>;  // [cl/gg] esplicita: le serializzazioni stanno in map_impl_.h
    template struct MapOwner_<kd_slam::d2::NodeType>;
  }

  namespace slam {
    template struct BundlerProc_<kd_slam::map::MapOwner_<kd_slam::d2::NodeType>>;
    template struct SLAMProc_<OptimizerProc_<TrackerProc_<kd_slam::map::MapOwner_<kd_slam::d2::NodeType>>>>;
  }

  namespace mop {
    // instantiated in mop.cpp
    extern template struct MopBase_<kd_slam::NodePoint2f>;
    extern template struct MopVoxel_<kd_slam::NodePoint2f>;
    extern template struct MopProjective_<kd_slam::NodePoint2f>;
  }
  
  using MopVoxel2D             = mop::MopVoxel_<kd_slam::NodePoint2f>;
  using MopProjective2D        = mop::MopProjective_<kd_slam::NodePoint2f>;
  using MultiViewICPFactor2D   = map::MultiViewICPFactor_<d2::NodeType>;
  using MultiViewCTICPFactor2D = map::MultiViewCTICPFactor_<d2::NodeType>;
  using KDFrame2D               = map::Map_<d2::NodeType>::Frame;      // [cl/gg] er Frame e' variabile, er pgo e' fattore:
  using KDPGOFactor2D           = map::Map_<d2::NodeType>::PGOFactor;  // [cl/gg] boss li vole registrati pe' salva' la mappa
  using VelocityPriorFactor2D  = slam::SLAM2D::SolverVelocityPriorFactor;
  using ZeroVelMotionModel2D  = slam::ZeroVelMotionModel_<slam::TrackerProc_<map::MapOwner_<d2::NodeType>>>;
  using ConstVelMotionModel2D  = slam::ConstVelMotionModel_<slam::TrackerProc_<map::MapOwner_<d2::NodeType>>>;
  template struct slam::ConstVelMotionModel_<slam::TrackerProc_<map::MapOwner_<d2::NodeType>>>;
  using OdometryMotionModel2D = slam::OdometryMotionModel_<slam::TrackerProc_<map::MapOwner_<d2::NodeType>>>;
  
  void registerSLAMTypes2D() {
    using namespace slam;
    solver_registerTypes();
    linear_solver_registerTypes();
    variables_and_factors_2d_registerTypes();
    
    BOSS_REGISTER_CLASS(SLAM2D);
    BOSS_REGISTER_CLASS(MopVoxel2D);
    BOSS_REGISTER_CLASS(MopProjective2D);
    BOSS_REGISTER_CLASS(Bundler2D);
    BOSS_REGISTER_CLASS(MultiViewICPFactor2D);
    BOSS_REGISTER_CLASS(MultiViewCTICPFactor2D);
    BOSS_REGISTER_CLASS(KDFrame2D);
    BOSS_REGISTER_CLASS(KDPGOFactor2D);
    BOSS_REGISTER_CLASS(VelocityPriorFactor2D);
    BOSS_REGISTER_CLASS(ZeroVelMotionModel2D);
    BOSS_REGISTER_CLASS(ConstVelMotionModel2D);
    BOSS_REGISTER_CLASS(OdometryMotionModel2D);
  }
}
