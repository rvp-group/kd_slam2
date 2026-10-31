#include "gravity_factor.h"
#include "srrg_solver/solver_core/error_factor_impl.cpp"
#include "srrg_solver/solver_core/instance_macros.h"
#include "srrg_geometry/geometry3d.h"

namespace kd_slam {
  namespace map {
    using namespace srrg2_solver;
    void GravityFactor::errorAndJacobian(bool error_only) {
      const auto& X = _variables.at<0>()->estimate();
      Eigen::Matrix3f R=X.linear().transpose();
      const auto& g   = _variables.at<1>()->estimate();
      _e=R*g-_measurement;
      if (error_only)
        return;
      
      _J.setZero();
      auto J_pose=jacobian<0>();
      auto J_g=jacobian<1>();
      J_pose.block<3,3>(0,3)=R*srrg2_core::geometry3d::skew(g);
      J_g=R;
    }

    
  } // namespace slam
} // namespace kd_slam
