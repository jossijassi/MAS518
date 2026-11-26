cmake_minimum_required(VERSION 3.8)
project(hmh_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# Xbox controller teleoperation of the arm
add_executable(xbox_teleop_node src/xbox_teleop_node.cpp)
target_compile_features(xbox_teleop_node PUBLIC cxx_std_17)
ament_target_dependencies(xbox_teleop_node rclcpp sensor_msgs)

install(TARGETS xbox_teleop_node
  DESTINATION lib/${PROJECT_NAME})

# Launch and parameter files, so `ros2 launch hmh_control ...` can find them
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_package()
