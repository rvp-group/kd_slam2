#pragma once
#include "flat_leaf_policy_.h"
#include "tree_predicates_.h"
#include "tree_cpu_.h"
#include "kd_slam/tree/tree_generator_.h"
#include "srrg_config/configurable.h"
#include <memory>

namespace kd_slam {

  template <typename Node_>
  struct TreeGenerator_ : public srrg2_core::Configurable {
    using NodeType         = Node_;
    using Scalar           = typename NodeType::Scalar;
    using VectorType       = typename NodeType::VectorType;
    using PointType        = typename NodeType::PointType;
    using TreeType         = TreeCPU_<Tree_<NodeType>>;
    using PointsVectorType = typename TreeType::PointsVectorType;

    PARAM(srrg2_core::PropertyBool,  propagate_normal,          "propagate normal from parent to children if flat enough", true, &_params_changed);
    PARAM(srrg2_core::PropertyInt,   tree_parallel_level,       "max tree depth to fork parallel construction (-1 = disabled)", 1, &_params_changed);
    PARAM(srrg2_core::PropertyInt,   tree_min_good_leaves,      "min good leaves to accept a tree",                       500,    &_params_changed);
    PARAM(srrg2_core::PropertyInt,   leaf_min_points,           "min points in leaf",                                     7,     &_params_changed);
    PARAM(srrg2_core::PropertyInt,   leaf_max_points,           "max points in leaf",                                     50,    &_params_changed);
    PARAM(srrg2_core::PropertyFloat, leaf_density,              "density of points in leaf [pts/m, m^2]",                 100.f, &_params_changed);
    PARAM(srrg2_core::PropertyFloat, leaf_min_normal_incidence, "min cos of incidence angle",                             0.1f,  &_params_changed);
    PARAM(srrg2_core::PropertyFloat, leaf_low_eigenvalue_threshold, "lambda_min above this: leaf discarded",                  1e-4f, &_params_changed);
    PARAM(srrg2_core::PropertyFloat, leaf_high_eigenvalue_threshold, "lambda_non-min below this: leaf discarded",                  1e-2f, &_params_changed);
    PARAM(srrg2_core::PropertyFloat, leaf_normal_eigenratio,    "below this the leaf is not flat enough",                 1e-1f, &_params_changed);

    FlatLeafPolicy_<NodeType>      policy;
    IsGoodLeafPredicate_<NodeType> good_leaf_predicate;

    void syncParams() {
      if (!_params_changed)
        return;
      policy.propagate_normal     = param_propagate_normal.constValue();
      policy.parallel_level       = param_tree_parallel_level.constValue();
      policy.min_points           = param_leaf_min_points.constValue();
      policy.max_points           = param_leaf_max_points.constValue();
      policy.leaf_density         = param_leaf_density.constValue();
      policy.min_normal_incidence = param_leaf_min_normal_incidence.constValue();
      policy.low_eigenvalue_threshold = param_leaf_low_eigenvalue_threshold.constValue();
      policy.high_eigenvalue_threshold = param_leaf_high_eigenvalue_threshold.constValue();
      policy.normal_eigenratio    = param_leaf_normal_eigenratio.constValue();
      _params_changed = false;
    }

    std::shared_ptr<TreeType> makeTree(PointsVectorType& src);
    void getNormals(std::vector<VectorType>& normals);
  protected:
    bool _params_changed = true;
  };

} // namespace kd_slam
