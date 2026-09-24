cmake_minimum_required(VERSION 3.8)
project(warehouse_manipulation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# M0 只安装目录骨架。M6 加入：
#   find_package(rclcpp rclcpp_action moveit_ros_planning_interface moveit_msgs
#                control_msgs tf2_ros tf2_geometry_msgs warehouse_msgs REQUIRED)
#   add_executable(grasp_action_server src/grasp_action_server.cpp) + ament_target_dependencies
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
