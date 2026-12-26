#include "variable_se3.h"
#include "srrg_solver/solver_core/instance_macros.h"
#include "srrg_solver/solver_core/variable_impl.cpp"
#include <srrg_geometry/geometry3d.h>

namespace srrg2_solver {
  using namespace srrg2_core;

  void VariableSE3Base::setZero()  {
    setEstimate(Isometry3f::Identity());
  }

  void VariableSE3Base::normalize() {
    Matrix3f R=_estimate.linear();
    Matrix3f E = R.transpose() * R;
    E.diagonal().array() -= 1;
    _estimate.linear() -= 0.5 * R * E;
    setEstimate(_estimate);
  }

  INSTANTIATE(VariableSE3EulerRight)
  INSTANTIATE(VariableSE3EulerLeft)
  INSTANTIATE(VariableSE3QuaternionRight)
  INSTANTIATE(VariableSE3QuaternionLeft)
  INSTANTIATE(VariableSE3ExpmapRight)
  INSTANTIATE(VariableSE3ExpmapLeft)
  
} // namespace srrg2_solver
