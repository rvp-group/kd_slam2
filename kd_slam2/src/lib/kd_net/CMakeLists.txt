add_library(kd_net SHARED
  udp_socket.cpp
  tcp_socket.cpp
  tiny_http.cpp
  json_item.cpp
  json_tokenizer.cpp
  json_parser.cpp
)


target_include_directories(kd_net PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src/lib>
  $<INSTALL_INTERFACE:include/kd_slam2>
)

add_library(kd_http SHARED
  kd_http_server.cpp
)

target_link_libraries(kd_http
  kd_slam_utils
  kd_net
  -Wl,--no-as-needed      
  kd_slam_3d_library
  kd_slam_2d_library

)

target_include_directories(kd_http PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src/lib>
  $<INSTALL_INTERFACE:include/kd_slam2>
)
