#include "variable_vector.h"

namespace srrg2_solver {

  using namespace srrg2_core;


  void VariableVectorDynamic::setZero() {
    _estimate.setZero();
  }

  int VariableVectorDynamic::perturbationDim() const {
    return _estimate.rows();
  }

  void VariableVectorDynamic::applyPerturbationRaw(const float* pert_data)  {
    last_perturbation=estimate();
    for (int i=0; i<_estimate.rows(); ++i)
      last_perturbation(i,0)+=pert_data[i];
    _estimate+=last_perturbation;
  }

  void VariableVectorDynamic::push()  {
    _updated = true;
    _stack.push_front(_estimate);
  }

  void VariableVectorDynamic::pop()  {
    assert(!_stack.empty() && "VariableVectorDynamic::push()| ERROR, invalid stack");
    _updated  = true;
    _estimate = _stack.front();
    _stack.pop_front();
  }
  
  void VariableVectorDynamic::discardTop()  {
    assert(!_stack.empty() && "VariableVectorDynamic::discardTop|ERROR, invalid stack");
    _stack.pop_front();
  }
    
  void VariableVectorDynamic::serialize(ObjectData& odata,IdContext& context)  {
    Identifiable::serialize(odata, context);
    odata.setInt("graph_id", this->graphId());
    odata.setInt("status", this->status());
    odata.setEigen<decltype(this->_estimate)>("estimate", this->_estimate);
  }
    
  void VariableVectorDynamic::deserialize(ObjectData& odata, IdContext& context) {
    Identifiable::deserialize(odata, context);
    this->setGraphId(odata.getInt("graph_id"));
    VariableBase::Status st;
    int s = odata.getInt("status");
    switch (s) {
    case VariableBase::Status::Active:
      st = VariableBase::Status::Active;
      break;
    case VariableBase::Status::NonActive:
      st = VariableBase::Status::NonActive;
      break;
    case VariableBase::Status::Fixed:
      st = VariableBase::Status::Fixed;
      break;
    default:
      throw std::runtime_error("Variable_::deserialize|ERROR, invalid status value in file");
    }
    this->setStatus(st);
    auto est = odata.getEigen<decltype(this->_estimate)>("estimate");
    this->setEstimate(est);
  }

  void VariableVectorDynamic::copyEstimate(const VariableBase& src) {
    const VariableVectorDynamic* other=dynamic_cast<const VariableVectorDynamic*>(&src);
    if (! other)
      throw std::runtime_error("VariableVector::copyEstimate| cast fail");
    _estimate=other->_estimate;
  }

}
