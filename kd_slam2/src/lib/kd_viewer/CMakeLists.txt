find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)



add_library(kd_viewer SHARED
  vbo_base.cpp
  camera_pose_vbo.cpp
  cloud_vbo.cpp
  line_segments_vbo.cpp
  drawable_kd_cloud.cpp
  drawable_base.cpp
  drawable_kd_slam.cpp
  glfw_viewer.cpp
  kd_viewer.cpp
)
target_compile_definitions(kd_viewer PUBLIC GL_GLEXT_PROTOTYPES)

# shaders compiled in: shaders/foo.frag -> <build>/foo_frag.h with
# static const char foo_frag[] and static const unsigned int foo_frag_len
file(GLOB SHADER_FILES ${CMAKE_CURRENT_SOURCE_DIR}/shaders/*.vert
                       ${CMAKE_CURRENT_SOURCE_DIR}/shaders/*.frag)
foreach(sh ${SHADER_FILES})
  get_filename_component(name ${sh} NAME_WE)
  get_filename_component(ext  ${sh} LAST_EXT)
  string(SUBSTRING ${ext} 1 -1 ext)
  set(hdr ${CMAKE_CURRENT_BINARY_DIR}/${name}_${ext}.h)
  add_custom_command(
    OUTPUT  ${hdr}
    COMMAND sh -c "xxd -i -n ${name}_${ext} ${sh} | sed -e 's/^unsigned char/static const char/' -e 's/^unsigned int/static const unsigned int/' > ${hdr}"
    DEPENDS ${sh}
    VERBATIM)
  target_sources(kd_viewer PRIVATE ${hdr})
endforeach()
target_include_directories(kd_viewer PRIVATE ${CMAKE_CURRENT_BINARY_DIR})

target_link_libraries(kd_viewer PUBLIC
  OpenGL::GL
  glfw
  kd_slam_event
  ${srrg2_solver_LIBRARIES}   # drawables include kd_slam typedefs -> solver/core headers
)

target_include_directories(kd_viewer PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src/lib>
    $<INSTALL_INTERFACE:include/kd_slam2>)

