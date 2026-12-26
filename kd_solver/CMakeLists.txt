# [claudio] kd_solver: the parts of srrg2_solver used by kd_slam2, in one library
cmake_minimum_required(VERSION 3.16)
project(kd_solver VERSION 1.0 LANGUAGES C CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Warray-bounds=0 -Wno-overloaded-virtual -Wno-unused-parameter)
add_compile_definitions(__host__= __device__=)

find_package(Eigen3 REQUIRED)
find_package(CXSparse REQUIRED)
find_package(CHOLMOD REQUIRED)
find_package(kd_core REQUIRED)

# the *_impl.cpp are included by the others, not compiled
add_library(kd_solver SHARED
  src/srrg_solver/solver_core/factor_base.cpp
  src/srrg_solver/solver_core/factor_graph.cpp
  src/srrg_solver/solver_core/factor_graph_interface.cpp
  src/srrg_solver/solver_core/factor_graph_view.cpp
  src/srrg_solver/solver_core/instances.cpp
  src/srrg_solver/solver_core/internals/linear_solvers/instances.cpp
  src/srrg_solver/solver_core/internals/linear_solvers/sparse_block_linear_solver.cpp
  src/srrg_solver/solver_core/internals/linear_solvers/sparse_block_linear_solver_cholesky.cpp
  src/srrg_solver/solver_core/internals/linear_solvers/sparse_block_linear_solver_cholesky_csparse.cpp
  src/srrg_solver/solver_core/internals/linear_solvers/sparse_block_linear_solver_cholmod_full.cpp
  src/srrg_solver/solver_core/internals/sparse_block_matrix/matrix_block.cpp
  src/srrg_solver/solver_core/internals/sparse_block_matrix/matrix_block_factory.cpp
  src/srrg_solver/solver_core/internals/sparse_block_matrix/sparse_block_cholesky.cpp
  src/srrg_solver/solver_core/internals/sparse_block_matrix/sparse_block_matrix.cpp
  src/srrg_solver/solver_core/iteration_algorithm_base.cpp
  src/srrg_solver/solver_core/iteration_algorithm_ddl.cpp
  src/srrg_solver/solver_core/iteration_algorithm_dl.cpp
  src/srrg_solver/solver_core/iteration_algorithm_gn.cpp
  src/srrg_solver/solver_core/robustifier.cpp
  src/srrg_solver/solver_core/robustifier_policy.cpp
  src/srrg_solver/solver_core/solver.cpp
  src/srrg_solver/solver_core/solver_action_base.cpp
  src/srrg_solver/solver_core/solver_stats.cpp
  src/srrg_solver/solver_core/termination_criteria.cpp
  src/srrg_solver/variables_and_factors/types_2d/instances.cpp
  src/srrg_solver/variables_and_factors/types_2d/se2_pose_pose_left_error_factor_ad.cpp
  src/srrg_solver/variables_and_factors/types_2d/variable_se2.cpp
  src/srrg_solver/variables_and_factors/types_2d/variable_se2_ad.cpp
  src/srrg_solver/variables_and_factors/types_3d/instances.cpp
  src/srrg_solver/variables_and_factors/types_3d/se3_pose_point_offset_error_factor.cpp
  src/srrg_solver/variables_and_factors/types_3d/se3_pose_pose_expmap_left_error_factor_ad.cpp
  src/srrg_solver/variables_and_factors/types_3d/se3_prior_offset_error_factor_ad.cpp
  src/srrg_solver/variables_and_factors/types_3d/variable_se3.cpp
  src/srrg_solver/variables_and_factors/types_3d/variable_se3_ad.cpp
  src/srrg_solver/variables_and_factors/types_common/instances.cpp
  src/srrg_solver/variables_and_factors/types_common/variable_vector.cpp
)

# headers are included as "srrg_solver/...", relative to src/
target_include_directories(kd_solver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/kd_solver>)
target_link_libraries(kd_solver PUBLIC
  kd_core::kd_core
  SuiteSparse::CHOLMOD
  SuiteSparse::CXSparse)

# ---- install ----
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(TARGETS kd_solver
  EXPORT  kd_solverTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})

install(DIRECTORY src/
  DESTINATION include/kd_solver
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp" PATTERN "*_impl.cpp")

install(EXPORT kd_solverTargets
  NAMESPACE   kd_solver::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kd_solver)

configure_package_config_file(cmake/kd_solverConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/kd_solverConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kd_solver)

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/kd_solverConfig.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kd_solver)
