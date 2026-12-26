#pragma once
#include <srrg_solver/solver_core/ad_error_factor.h>
#include <srrg_solver/variables_and_factors/types_2d/variable_se2_ad.h>

namespace srrg2_solver{
  using namespace srrg2_core;

  //! 1. we construct a functor representing our error function
  //! deriving it from ADMultiErrorFunctor_<ErrorDim, Variables...>
  //! Variables is a list of all variables we use in the computation

  class SE2PosePoseLeftErrorFactorAD
    : public ADErrorFactor_<3, VariableSE2LeftAD, VariableSE2LeftAD>,
      public MeasurementOwnerEigen_<Isometry2f> {
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    using BaseType          = ADErrorFactor_<3, VariableSE2LeftAD, VariableSE2LeftAD>;
    using VariableTupleType = typename BaseType::VariableTupleType;

    // we implement an operator that retrieves the value from the
    // var set and computes the error (in dual value format)
    BaseType::ADErrorVectorType operator()(VariableTupleType& vars) final {
      //! to retrieve a variable you should know the position in the parameter pack
      //! and the type
      const Isometry2_<DualValuef>& from = vars.at<0>()->adEstimate();
      const Isometry2_<DualValuef>& to   = vars.at<1>()->adEstimate();
      Isometry2_<DualValuef> error   = _inverse_measurement * from.inverse() * to;
      return geometry2d::t2v(error);
    }

    // define this to set the measurement and make the error function ready
    // this will be visible in the factor!
    void setMeasurement(const Isometry2f& iso) override {
      _measurement        = iso;
      Isometry2f inv_meas = iso.inverse();
      convertMatrix(_inverse_measurement, inv_meas);
    }

  protected:
    // here we store the measurement
    Isometry2_<DualValuef> _inverse_measurement;
  };
} // namespace srrg2_solver_extras
