set(SLAM_LIBS
  kd_viewer
  -Wl,--no-as-needed      
  kd_slam_3d_library
  kd_slam_2d_library
)

list(APPEND SLAM_LIBS -Wl,--as-needed)

add_executable(kd_slam kd_slam.cpp)
target_link_libraries(kd_slam ${SLAM_LIBS}
  kd_http
)

add_executable(kd_tumtool kd_tumtool.cpp)
target_link_libraries(kd_tumtool ${SLAM_LIBS}
  -Wl,--no-as-needed
  kd_tools
)

add_executable(kd_bundler kd_bundler.cpp)
target_link_libraries(kd_bundler ${SLAM_LIBS}
  kd_http
)

add_executable(kd_converter kd_converter.cpp)
target_link_libraries(kd_converter ${SLAM_LIBS} )

add_executable(kd_map_replay kd_map_replay.cpp)
target_link_libraries(kd_map_replay ${SLAM_LIBS} )

add_executable(kd_translator kd_translator.cpp)
target_link_libraries(kd_translator ${SLAM_LIBS} )


# [claudio/gg] scratchpad der mescing, nun s'installa
add_executable(kd_leaf_mesh_test kd_leaf_mesh.cpp)
target_link_libraries(kd_leaf_mesh_test kd_mesh)

# [claudio/gg] er mescer da config (kd_mesh::MesherBase pe' nome)
add_executable(kd_mesher kd_mesher.cpp)
target_link_libraries(kd_mesher kd_mesh)
