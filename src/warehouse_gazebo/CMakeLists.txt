cmake_minimum_required(VERSION 3.8)
project(warehouse_gazebo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# M0 只安装目录骨架。M3 会在这里加入麦轮运动学的 gz-sim system plugin（需要 gz-sim7 头文件）。
install(DIRECTORY worlds models config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
