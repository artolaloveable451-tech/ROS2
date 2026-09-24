cmake_minimum_required(VERSION 3.8)
project(warehouse_description)

find_package(ament_cmake REQUIRED)

# M0 只安装目录骨架（含 .gitkeep），M3 填入真实的 xacro/urdf/mesh。
install(DIRECTORY urdf meshes config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
