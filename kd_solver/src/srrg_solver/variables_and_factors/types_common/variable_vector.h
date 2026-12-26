#pragma once
#include "srrg_solver/solver_core/variable.h"
#include <srrg_geometry/geometry_defs.h>

namespace srrg2_solver {

  using namespace srrg2_core;

  /** @brief 2D Point Variable.
   */
  template <int Dim_>
  struct NestedVectorDeclarator_ {
    template <typename Scalar_>
    using VectorType = Vector_<Scalar_, Dim_>;
  };


  template <int Dim_>
  class VariableVector_ : public Variable_<Dim_,
                                           NestedVectorDeclarator_<Dim_>:: template VectorType > {
  public:
    static constexpr int Dim=Dim_;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    using BaseVariableType = VariableVector_<Dim_>;
    using EstimateType = typename NestedVectorDeclarator_<Dim_>::template VectorType<float>;
    using ADEstimateType = typename NestedVectorDeclarator_<Dim_>::template VectorType<DualValuef>;
    
      
    virtual ~VariableVector_() = default;
    virtual void setZero() override;
    virtual void applyPerturbation(const typename BaseVariableType::EstimateType& pert) override;
  };

  class VariableVectorDynamic : public VariableBase {
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    using BaseVariableType = VariableVectorDynamic;
    using EstimateType = Eigen::Matrix<float, Eigen::Dynamic, 1>;
    using ADEstimateType = Eigen::Matrix<DualValuef, Eigen::Dynamic, 1>;

    void setZero() override;
    int perturbationDim() const override;
    void applyPerturbationRaw(const float* pert_data);
    void push() override;
    void pop() override;
    void discardTop() override;    
    virtual ~VariableVectorDynamic()=default;
    void serialize(ObjectData& odata,IdContext& context) override;    
    void deserialize(ObjectData& odata, IdContext& context) override;
    void copyEstimate(const VariableBase& src) override;
    inline const EstimateType& estimate() const {return _estimate;}
    inline void setEstimate(const EstimateType& estimate_) {
      _estimate=estimate_;
      _updated=true;
    }
  protected:
    EstimateType _estimate, last_perturbation;
    std::list<EstimateType, Eigen::aligned_allocator<EstimateType>> _stack;
  };

} // namespace srrg2_solver
