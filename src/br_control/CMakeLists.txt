cmake_minimum_required(VERSION 3.8)
project(br_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(goto_stairs src/goto_stairs.cpp)
ament_target_dependencies(goto_stairs rclcpp geometry_msgs nav_msgs sensor_msgs)

add_executable(compass_node src/compass_node.cpp)
ament_target_dependencies(compass_node rclcpp sensor_msgs std_msgs)

add_executable(drive_node src/drive_node.cpp)
ament_target_dependencies(drive_node rclcpp geometry_msgs nav_msgs std_msgs)

add_executable(gripper_node src/gripper_node.cpp)
ament_target_dependencies(gripper_node rclcpp std_msgs)

add_executable(stairs_node src/stairs_node.cpp)
ament_target_dependencies(stairs_node rclcpp sensor_msgs std_msgs)

add_executable(mission_node src/mission_node.cpp)
ament_target_dependencies(mission_node rclcpp geometry_msgs std_msgs)

install(TARGETS
  goto_stairs
  compass_node
  drive_node
  gripper_node
  stairs_node
  mission_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
