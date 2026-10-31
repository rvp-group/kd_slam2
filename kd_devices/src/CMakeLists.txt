# devices are srrg2 Configurables
set(DEVICE_LIBS
  kd_slam2::kd_net
  srrg2_core::srrg2_system_utils_library
  srrg2_core::srrg2_config_library
  srrg2_core::srrg2_property_library
  srrg2_core::srrg2_boss_library
)

# all the devices and the ouster parser, registered on load
add_library(kd_devices SHARED
  core/device_base.cpp core/device_file.cpp core/packet_logger.cpp core/dev_server.cpp
  cam/v4l_cam.cpp
  gps/usb_gps.cpp gps/serial_linux.cpp
  ouster/ouster_sensor.cpp ouster/ouster_parser.cpp ouster/ouster_metadata.cpp
  ouster/legacy_profile.cpp ouster/rng19_profile.cpp
  ouster/ouster_geometry.cpp ouster/ouster_calib.cpp ouster/ouster_squeezer.cpp)
target_link_libraries(kd_devices PUBLIC ${DEVICE_LIBS})
target_include_directories(kd_devices PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:include/kd_devices>)

add_executable(devserver apps/devserver.cpp)
target_link_libraries(devserver kd_devices)

add_executable(ouread apps/ouread.cpp)
target_link_libraries(ouread kd_devices)

# the bridge to kd_slam: kd_io messages and readers only, no cuda, no viewer
add_library(kd_io_ouster SHARED
  kd_bridge/ouster_event.cpp
  kd_bridge/ouster_message_reader.cpp
  kd_bridge/ouster_cloud_data.cpp
  kd_bridge/ouster_scan_data.cpp
  kd_bridge/squeezer_message_reader.cpp)
target_link_libraries(kd_io_ouster kd_devices kd_slam2::kd_io kd_slam2::kd_slam_event)
