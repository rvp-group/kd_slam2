#pragma once
#include <srrg_solver/solver_core/factor.h>
#include "kd_slam/icp/icp_.h"
#include "kd_slam/tree/tree_.h"
#include "map_common.h"
#include "map_traits_.h"

namespace kd_slam {
  namespace map {
    using namespace srrg2_solver;

    template <typename Node_>
    struct MultiViewICPFactor_
      : public Factor_<VariablePtrTuple_<typename MapTraits_<Node_>::SolverVariableType,
                                         typename MapTraits_<Node_>::SolverVariableType>> {

      using SolverVariableType = typename MapTraits_<Node_>::SolverVariableType;
      using BaseSolverType     = Factor_<VariablePtrTuple_<SolverVariableType,
                                                            SolverVariableType>>;
      using ICP                = typename icp::ICPType_<Node_>::ICP;   // [cl/gg] i campi de KD fusi qua dentro
      using Tree               = Tree_<Node_>;
      using Scalar             = typename Node_::Scalar;

      using BaseSolverType::_enabled;
      using BaseSolverType::variables;
      using BaseSolverType::_H_blocks;
      using BaseSolverType::_b_blocks;
      using BaseSolverType::robustify;
      using BaseSolverType::_stats;

      void compute(bool chi_only = false, bool force = false) override;

      int  measurementDim() const override { return _measurement_dim; }
      bool isValid()        const override { return _is_valid; }
      void serialize(srrg2_core::ObjectData& odata, srrg2_core::IdContext& ctx) override;
      void deserialize(srrg2_core::ObjectData& odata, srrg2_core::IdContext& ctx) override;
      
      // [cl/gg] scritti a mano, si nun ce stanno se rompe
      int fromRef() const {return this->variableId(0);}
      int toRef()   const {return this->variableId(1);}

      KDFactorType type        = ICPMultiView;
      bool         is_valid    = true;
      bool         force_valid = false;
      ICP*   icp         = nullptr;
      Tree*  tree_moving = nullptr;
      Tree*  tree_fixed  = nullptr;
      Scalar disable_hit_ratio = 1;

      int           _measurement_dim = 0;
      bool          _is_valid        = true;
      
    };

  } // namespace slam
} // namespace kd_slam
