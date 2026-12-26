//! include all the types you declared here
#include "instances.h"
#include "variable_se3_ad.h"
#include "se3_pose_point_offset_error_factor.h"
#include "se3_pose_pose_expmap_left_error_factor_ad.h"
#include "se3_prior_offset_error_factor_ad.h"

//! we try to instantiate all solvers
namespace srrg2_solver {
  using namespace srrg2_core;

  // this is the function you have to call to initialize
  // the serialization subsystem
  void variables_and_factors_3d_registerTypes() {
    BOSS_REGISTER_CLASS(VariableSE3QuaternionRight);
    BOSS_REGISTER_CLASS(VariableSE3QuaternionRightAD);
    BOSS_REGISTER_CLASS(VariableSE3QuaternionLeft);
    BOSS_REGISTER_CLASS(VariableSE3QuaternionLeftAD);
    BOSS_REGISTER_CLASS(VariableSE3ExpmapRight);
    BOSS_REGISTER_CLASS(VariableSE3ExpmapRightAD);
    BOSS_REGISTER_CLASS(VariableSE3ExpmapLeft);
    BOSS_REGISTER_CLASS(VariableSE3ExpmapLeftAD);
    BOSS_REGISTER_CLASS(VariableSE3EulerRight);
    BOSS_REGISTER_CLASS(VariableSE3EulerRightAD);
    BOSS_REGISTER_CLASS(VariableSE3EulerLeft);
    BOSS_REGISTER_CLASS(VariableSE3EulerLeftAD);
    BOSS_REGISTER_CLASS(SE3PosePointOffsetErrorFactor);
    BOSS_REGISTER_CLASS(SE3PriorOffsetErrorFactorAD);
    BOSS_REGISTER_CLASS(SE3PosePoseExpmapLeftErrorFactorAD);
  }
} // namespace srrg2_solver
