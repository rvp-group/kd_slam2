# [claudio] kd_confviz: the config visualizer (from srrg2_config_visualizer) on kd_core
cmake_minimum_required(VERSION 3.16)
project(kd_confviz LANGUAGES C CXX)

# compile options (formerly from srrg_cmake_modules, no cuda)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIC -Wall -Warray-bounds=0 -Wno-overloaded-virtual -Wno-unused-parameter")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -std=gnu99 -fPIC -Wall -Warray-bounds=0 -Wno-unused-parameter")
add_definitions(-D__host__=/**/ -D__device__=/**/)

# [claudio] IMGUI_NODE_EDITOR_ROOT is ours (used by the Find*.cmake), not a hint for find_package
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 OLD)
endif()
set(IMGUI_NODE_EDITOR_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/src/third_party/imgui-node-editor)
list(APPEND CMAKE_MODULE_PATH ${IMGUI_NODE_EDITOR_ROOT}/CMakeModules)

find_package(kd_core REQUIRED)
find_package(OpenGL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(imgui REQUIRED)
find_package(glfw3 3 REQUIRED)
find_package(imgui_node_editor REQUIRED)

include_directories(
  src
  ${OPENGL_INCLUDE_DIR}
  ${EIGEN3_INCLUDE_DIR}
  ${kd_core_INCLUDE_DIRS}
  )

add_subdirectory(src)

# application only, no consumers: install the app and the shared libs it loads
# (imgui and imgui_node_editor are static)
install(
  TARGETS
  app_node_editor
  srrg_config_visualizer_library
  Application
  blueprint-utilities
  gl3w
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  )
