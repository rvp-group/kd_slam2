# [claudio] kd_core: the parts of srrg2_core used by kd_slam2, in one library
cmake_minimum_required(VERSION 3.16)
project(kd_core VERSION 1.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Warray-bounds=0 -Wno-overloaded-virtual -Wno-unused-parameter)
add_compile_definitions(__host__= __device__=)

find_package(Eigen3 REQUIRED)

add_library(kd_core SHARED
  src/srrg_system_utils/chrono.cpp
  src/srrg_system_utils/env.cpp
  src/srrg_system_utils/parse_command_line.cpp
  src/srrg_system_utils/system_utils.cpp

  src/srrg_boss/blob.cpp
  src/srrg_boss/deserializer.cpp
  src/srrg_boss/id_context.cpp
  src/srrg_boss/id_placeholder.cpp
  src/srrg_boss/identifiable.cpp
  src/srrg_boss/json_object_writer.cpp
  src/srrg_boss/json_recursive_object_parser.cpp
  src/srrg_boss/object_data.cpp
  src/srrg_boss/object_parser.cpp
  src/srrg_boss/object_writer.cpp
  src/srrg_boss/serializable.cpp
  src/srrg_boss/serialization_context.cpp
  src/srrg_boss/serializer.cpp

  src/srrg_property/property.cpp
  src/srrg_property/property_container.cpp
  src/srrg_property/property_container_manager.cpp
  src/srrg_property/property_eigen.cpp
  src/srrg_property/property_identifiable.cpp

  src/srrg_config/configurable.cpp
  src/srrg_config/preemptible.cpp
)

# headers are included as "srrg_boss/...", relative to src/
target_include_directories(kd_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/kd_core>)
target_link_libraries(kd_core PUBLIC Eigen3::Eigen PRIVATE ${CMAKE_DL_LIBS})

# ---- install ----
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(TARGETS kd_core
  EXPORT  kd_coreTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})

install(DIRECTORY src/
  DESTINATION include/kd_core
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp")

install(EXPORT kd_coreTargets
  NAMESPACE   kd_core::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kd_core)

configure_package_config_file(cmake/kd_coreConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/kd_coreConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kd_core)

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/kd_coreConfig.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kd_core)
