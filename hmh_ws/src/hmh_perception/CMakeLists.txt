cmake_minimum_required(VERSION 3.8)
project(hmh_perception)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Detection algorithm as a separate library without ROS dependencies
add_library(riser_detector src/riser_detector.cpp)
target_include_directories(riser_detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(riser_detector PUBLIC cxx_std_17)

# ROS node using the library
add_executable(riser_detector_node src/riser_detector_node.cpp)
target_link_libraries(riser_detector_node riser_detector)
ament_target_dependencies(riser_detector_node
  rclcpp sensor_msgs geometry_msgs visualization_msgs)

install(TARGETS riser_detector_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
