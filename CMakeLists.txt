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

add_executable(tf_bag_analysis src/tf_bag_analysis.cpp)
ament_target_dependencies(tf_bag_analysis
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  tf2_msgs
  geometry_msgs
)

add_executable(tf_relative_pose_plot src/tf_relative_pose_plot.cpp)
ament_target_dependencies(tf_relative_pose_plot
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  tf2_msgs
  geometry_msgs
  tf2
  tf2_ros
)

install(TARGETS tf_bag_analysis tf_relative_pose_plot
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
