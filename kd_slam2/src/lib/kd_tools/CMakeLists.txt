set(SLAM_LIBS
  -Wl,--no-as-needed      
  kd_slam_3d_library
  kd_slam_2d_library
)


add_library(kd_tools SHARED
  kd_tumtool.cpp)
target_link_libraries(kd_tools
  ${SLAM_LIBS} kd_io kd_mesh)

target_include_directories(kd_tools PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src/lib>
    $<INSTALL_INTERFACE:include/kd_slam2>)

