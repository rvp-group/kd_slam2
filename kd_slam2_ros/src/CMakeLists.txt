# rosbag2 reader/writer + ros2 live reader/publisher for kd_io; conversions in ros_conversions; registers when loaded (-dl) or linked
add_library(kd_io_rosbag SHARED ros_conversions.cpp rosbag2_message_reader.cpp rosbag2_message_writer.cpp ros2_live_message_reader.cpp ros2_message_publisher.cpp)
target_include_directories(kd_io_rosbag PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
  $<INSTALL_INTERFACE:include/kd_slam2_ros>)
target_link_libraries(kd_io_rosbag kd_slam2::kd_io rosbag2_cpp::rosbag2_cpp rosbag2_transport::rosbag2_transport rclcpp::rclcpp)
ament_target_dependencies(kd_io_rosbag sensor_msgs nav_msgs tf2_msgs rosgraph_msgs kd_slam2_msgs)

# bag converters (formerly in kd_eval_tools)
add_executable(kitti2ros2bag kitti2ros2bag.cpp)
ament_target_dependencies(kitti2ros2bag rclcpp rosbag2_cpp rosbag2_storage sensor_msgs)

add_executable(odom2tum odom2tum.cpp)
ament_target_dependencies(odom2tum rclcpp nav_msgs)

# [cl/gg] kd_slam co' er publisher ROS (marker dei KF frame_locked, tf, nuvola corrente). Link come kd_slam.
add_executable(kd_slam_ros kd_slam_ros.cpp)
target_link_libraries(kd_slam_ros
  kd_slam2::kd_viewer
  -Wl,--no-as-needed
  kd_slam2::kd_slam_3d_library
  kd_slam2::kd_slam_2d_library
  -Wl,--as-needed
  rclcpp::rclcpp)
ament_target_dependencies(kd_slam_ros sensor_msgs visualization_msgs geometry_msgs tf2_ros)

install(TARGETS kd_io_rosbag
  EXPORT kd_slam2_rosTargets
  LIBRARY DESTINATION lib)
install(FILES ros_conversions.h rosbag2_message_reader.h rosbag2_message_writer.h ros2_live_message_reader.h ros2_message_publisher.h
  DESTINATION include/kd_slam2_ros)
install(TARGETS kitti2ros2bag odom2tum kd_slam_ros
  RUNTIME DESTINATION lib/${PROJECT_NAME})
