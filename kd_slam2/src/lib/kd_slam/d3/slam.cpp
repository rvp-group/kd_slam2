#include "srrg_boss/serializable.h"
#include "slam.h"
#include "kd_slam/slam/slam_proc_impl_.h"
#include <iostream>

#include "srrg_solver/solver_core/instances.h"
#include "srrg_solver/variables_and_factors/types_3d/instances.h"
#include "srrg_solver/variables_and_factors/types_common/instances.h"
#include "srrg_solver/solver_core/internals/linear_solvers/instances.h"
#include "typedefs.h"


#include <srrg_solver/solver_core/error_factor_impl.cpp>
#include <srrg_solver/solver_core/measurement_owner_impl.cpp>
#include "kd_slam/map/velocity_prior_factor_impl_.h"
#include "kd_slam/map/multiview_icp_factor_impl_.h"
#include "kd_slam/map/multiview_cticp_factor_impl_.h"
#include "kd_slam/bundler/bundler_proc_impl_.h"
#include "kd_slam/optimizer/optimizer_proc_impl_.h"
#include "kd_slam/motion_model/hybrid_cvgyro_motion_model_.h"
#include "kd_slam/motion_model/odometry_motion_model_.h"
#include "kd_slam/mop/mop_voxel_.h"
#include "kd_slam/mop/mop_projective_.h"

using namespace std;

namespace kd_slam{
  using namespace srrg2_solver;

  namespace map {
    template struct Map_<kd_slam::d3::NodeType>;  // [cl/gg] esplicita: le serializzazioni stanno in map_impl_.h
    template struct MapOwner_<kd_slam::d3::NodeType>;
  }
  
  namespace slam {
    template struct BundlerProc_<kd_slam::map::MapOwner_<kd_slam::d3::NodeType>>;
    template struct SLAMProc_<OptimizerProc_<TrackerProc_<kd_slam::map::MapOwner_<kd_slam::d3::NodeType>>>>;
  }

  namespace mop {
    // instantiated in mop.cpp
    extern template struct MopBase_<kd_slam::NodePoint3f>;
    extern template struct MopVoxel_<kd_slam::NodePoint3f>;
    extern template struct MopProjective_<kd_slam::NodePoint3f>;
  }

  using MopVoxel3D             = mop::MopVoxel_<kd_slam::NodePoint3f>;
  using MopProjective3D        = mop::MopProjective_<kd_slam::NodePoint3f>;
  using MultiViewICPFactor3D   = map::MultiViewICPFactor_<d3::NodeType>;
  using MultiViewCTICPFactor3D = map::MultiViewCTICPFactor_<d3::NodeType>;
  using KDFrame3D               = map::Map_<d3::NodeType>::Frame;      // [cl/gg] er Frame e' variabile, er pgo e' fattore:
  using KDPGOFactor3D           = map::Map_<d3::NodeType>::PGOFactor;  // [cl/gg] boss li vole registrati pe' salva' la mappa
  using VelocityPriorFactor3D  = slam::SLAM3D::SolverVelocityPriorFactor;
  using ZeroVelMotionModel3D  = slam::ZeroVelMotionModel_<slam::TrackerProc_<map::MapOwner_<d3::NodeType>>>;
  using ConstVelMotionModel3D  = slam::ConstVelMotionModel_<slam::TrackerProc_<map::MapOwner_<d3::NodeType>>>;
  using HybridCVGyroMotionModel3D        = slam::HybridCVGyroMotionModel_<slam::TrackerProc_<map::MapOwner_<d3::NodeType>>>;
  using OdometryMotionModel3D  = slam::OdometryMotionModel_<slam::TrackerProc_<map::MapOwner_<d3::NodeType>>>;
  template struct slam::ConstVelMotionModel_<slam::TrackerProc_<map::MapOwner_<d3::NodeType>>>;
  template struct slam::OdometryMotionModel_<slam::TrackerProc_<map::MapOwner_<d3::NodeType>>>;
    
  void registerSLAMTypes3D() {
    using namespace slam;
    solver_registerTypes();
    linear_solver_registerTypes();
    variables_and_factors_3d_registerTypes();

    BOSS_REGISTER_CLASS(SLAM3D);
    BOSS_REGISTER_CLASS(MopVoxel3D);
    BOSS_REGISTER_CLASS(MopProjective3D);
    BOSS_REGISTER_CLASS(Bundler3D);
    BOSS_REGISTER_CLASS(MultiViewICPFactor3D);
    BOSS_REGISTER_CLASS(MultiViewCTICPFactor3D);
    BOSS_REGISTER_CLASS(KDFrame3D);
    BOSS_REGISTER_CLASS(KDPGOFactor3D);
    BOSS_REGISTER_CLASS(VelocityPriorFactor3D);
    BOSS_REGISTER_CLASS(ZeroVelMotionModel3D); 
    BOSS_REGISTER_CLASS(ConstVelMotionModel3D);
    BOSS_REGISTER_CLASS(OdometryMotionModel3D);
    BOSS_REGISTER_CLASS(HybridCVGyroMotionModel3D);

  }
}
