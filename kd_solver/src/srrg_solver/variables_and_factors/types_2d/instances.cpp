//! include all the types you declared here
#include "instances.h"
#include "variable_se2_ad.h"
#include "se2_pose_pose_left_error_factor_ad.h"

//! we try to instantiate all solvers
namespace srrg2_solver {
  using namespace srrg2_core;

  // this is the function you have to call to initialize
  // the serialization subsystem
  void variables_and_factors_2d_registerTypes() {
    BOSS_REGISTER_CLASS(VariableSE2Right);
    BOSS_REGISTER_CLASS(VariableSE2RightAD);
    BOSS_REGISTER_CLASS(VariableSE2Left);
    BOSS_REGISTER_CLASS(VariableSE2LeftAD);
    BOSS_REGISTER_CLASS(SE2PosePoseLeftErrorFactorAD);
  }
} // namespace srrg2_solver
