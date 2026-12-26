#pragma once
#include <srrg_solver/solver_core/factor.h>
#include "kd_slam/cticp/cticp_.h"
#include "kd_slam/tree/tree_.h"
#include "map_common.h"
#include "map_traits_.h"

namespace kd_slam {
  namespace map {
    using namespace srrg2_solver;

    template <typename Node_>
    struct MultiViewCTICPFactor_
      : public Factor_<VariablePtrTuple_<typename MapTraits_<Node_>::SolverVariableType,
                                         typename MapTraits_<Node_>::SolverVelocityVariableType,
                                         typename MapTraits_<Node_>::SolverVariableType,
                                         typename MapTraits_<Node_>::SolverVelocityVariableType>> {

      using SolverVariableType         = typename MapTraits_<Node_>::SolverVariableType;
      using SolverVelocityVariableType = typename MapTraits_<Node_>::SolverVelocityVariableType;
      using BaseSolverType             = Factor_<VariablePtrTuple_<SolverVariableType,
                                                                    SolverVelocityVariableType,
                                                                    SolverVariableType,
                                                                    SolverVelocityVariableType>>;
      using CTICP                      = typename cticp::CTICPType_<Node_>::ICP;  // [cl/gg] i campi de KD fusi qua dentro
      using Tree                       = Tree_<Node_>;
      using Scalar                     = typename Node_::Scalar;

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
      
      // [cl/gg] scritti a mano: (pose_from, vel_from, pose_to, vel_to), er to sta ar 2, mica all'1
      int fromRef()    const {return this->variableId(0);}
      int velFromRef() const {return this->variableId(1);}
      int toRef()      const {return this->variableId(2);}
      int velToRef()   const {return this->variableId(3);}

      KDFactorType type        = CTICPMultiView;
      bool         is_valid    = true;
      bool         force_valid = false;
      CTICP* cticp       = nullptr;
      Tree*  tree_moving = nullptr;
      Tree*  tree_fixed  = nullptr;
      Scalar disable_hit_ratio = 1;

      int           _measurement_dim = 0;
      bool          _is_valid        = true;
    };

  } // namespace slam
} // namespace kd_slam
