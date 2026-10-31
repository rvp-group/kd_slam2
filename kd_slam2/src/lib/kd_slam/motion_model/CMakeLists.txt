set(IMU_FILTER_FILES imu_filter.cpp imu_filter_setup.cpp imu_log.cpp)
add_library(kd_slam_motion_model SHARED  pose_integrator.cpp ${IMU_FILTER_FILES})

add_executable(imu_filter_test imu_filter_test.cpp ${IMU_FILTER_FILES})

target_include_directories(kd_slam_motion_model PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src/lib>
  $<INSTALL_INTERFACE:include/kd_slam2>
)
