#pragma once
#include <srrg_solver/solver_core/error_factor.h>
#include <srrg_solver/solver_core/measurement_owner.h>
#include <srrg_solver/variables_and_factors/types_common/all_types.h>
#include "srrg_solver/variables_and_factors/types_3d/variable_se3_ad.h"

namespace kd_slam {
  namespace map {
    using namespace srrg2_solver;

    // Unary prior that pulls a VariableVector_<N> toward a measured velocity.
    // Set the information matrix to damping * I before adding to the graph.
    struct VelocityGravityFactor
      : public ErrorFactor_<3, srrg2_solver::VariableSE3ExpmapLeftAD, VariableVector3 >,
        public MeasurementOwnerEigen_<Eigen::Vector3f> {

      void errorAndJacobian(bool error_only = false) override;
    };

  } // namespace slam
} // namespace kd_slam
