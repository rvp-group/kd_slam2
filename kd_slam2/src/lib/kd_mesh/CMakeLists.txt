# [claudio/gg] er mescing: arbero sui VPoint, voxel, marching cubes, mescer configurabili
add_library(kd_mesh SHARED
  vpoint_tree.cpp
  voxelize.cpp
  marching_cubes.cpp
  mesher_base.cpp
  support.cpp
  support_visit.cpp
  brick_grid.cpp
  smearer.cpp
  stitch.cpp
  mesher_preview.cpp
  mesher_mc.cpp
  mesher_fan.cpp
)
target_link_libraries(kd_mesh PUBLIC
  ${kd_core_LIBRARIES}
  kd_io
  kd_slam_icp_3d
)
target_include_directories(kd_mesh PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src/lib>
  $<INSTALL_INTERFACE:include/kd_slam2>
)
