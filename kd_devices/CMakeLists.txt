cmake_minimum_required(VERSION 3.24)
project(kd_devices VERSION 1.0 LANGUAGES C CXX)

# compile options (formerly from srrg_cmake_modules, no cuda)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIC -Wall -Warray-bounds=0 -Wno-overloaded-virtual -Wno-unused-parameter")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -std=gnu99 -fPIC -Wall -Warray-bounds=0 -Wno-unused-parameter")
add_definitions(-D__host__=/**/ -D__device__=/**/)

find_package(Eigen3 REQUIRED)
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)
find_package(srrg2_core REQUIRED)
find_package(srrg2_solver REQUIRED)
find_package(kd_slam2 REQUIRED)

include_directories(
  ${EIGEN3_INCLUDE_DIR}
  ${srrg2_core_INCLUDE_DIRS}
  ${srrg2_solver_INCLUDE_DIRS}
  ${kd_slam2_INCLUDE_DIRS}
  src
)

add_subdirectory(src)


# ---- install ----
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(TARGETS kd_devices kd_io_ouster devserver ouread
  EXPORT  kd_devicesTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})

install(DIRECTORY src/
  DESTINATION include/kd_devices
  FILES_MATCHING PATTERN "*.h")

install(EXPORT kd_devicesTargets
  NAMESPACE   kd_devices::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kd_devices)

configure_package_config_file(cmake/kd_devicesConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/kd_devicesConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kd_devices)

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/kd_devicesConfig.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kd_devices)
