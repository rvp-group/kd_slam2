#include "instances.h"
#include "sparse_block_linear_solver_cholesky.h"
#include "sparse_block_linear_solver_cholesky_csparse.h"
#include "sparse_block_linear_solver_cholmod_full.h"

namespace srrg2_solver {

  void linear_solver_registerTypes() {
    BOSS_REGISTER_CLASS(SparseBlockLinearSolverCholeskyCSparse);
    BOSS_REGISTER_CLASS(SparseBlockLinearSolverCholmodFull);
    BOSS_REGISTER_CLASS(SparseBlockLinearSolverCholesky);
  }
} // namespace srrg2_solver
