cmake_minimum_required(VERSION 3.8)
project(warehouse_description)

find_package(ament_cmake REQUIRED)

# M0 只安装目录骨架（含 .gitkeep），M3 填入真实的 xacro/urdf/mesh。
install(DIRECTORY urdf meshes config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  # 只启用 CMake 风格检查（lint_cmake）。其余 linter 的启用/停用条件是显式写出来的，
  # 避免"看起来在检查、其实一个都没跑"：
  #   copyright / cpplint / cppcheck / uncrustify -> M6 有 C++ 源码、补齐 LICENSE 与版权头后开启
  #   flake8 / pep257 -> 本包没有 Python 源码（Python 包各自已启用）
  #   xmllint -> 会尝试联网取 schema，本机外网受限；package.xml 的合法性由构建期 catkin_pkg 校验覆盖
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cppcheck_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_flake8_FOUND TRUE)
  set(ament_cmake_pep257_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_xmllint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()
endif()
ament_package()
