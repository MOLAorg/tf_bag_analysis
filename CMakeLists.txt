cmake_minimum_required(VERSION 3.8)
project(tf_bag_analysis)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Exported CMake targets (ament_target_dependencies() was removed in ROS 2
# lyrical):
add_executable(tf_bag_analysis src/tf_bag_analysis.cpp)
target_link_libraries(tf_bag_analysis
  rclcpp::rclcpp
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  ${tf2_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
)

add_executable(tf_relative_pose_plot src/tf_relative_pose_plot.cpp)
target_link_libraries(tf_relative_pose_plot
  rclcpp::rclcpp
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  ${tf2_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
)

# In bin, to run them directly once the workspace is sourced, and in
# lib/<package>, where `ros2 run` looks for them:
install(TARGETS tf_bag_analysis tf_relative_pose_plot
  DESTINATION bin
)
install(TARGETS tf_bag_analysis tf_relative_pose_plot
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
