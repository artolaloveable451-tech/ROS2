cmake_minimum_required(VERSION 3.8)
project(warehouse_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# 底盘抽象层（D1 待定项的当前落点）：
#   kinematics.py 是 Python 库（纯函数，可单元测试）
#   base_driver_node.py 安装为可执行文件 base_driver_node
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/base_driver_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME base_driver_node
)

install(DIRECTORY launch config maps rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  # 见 warehouse_msgs/CMakeLists.txt 的说明：显式停用暂不适用或依赖外网的 linter
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cppcheck_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_xmllint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()

  # 拓扑契约测试：参数面与组合结构必须与 docs/architecture.md 一致
  ament_add_pytest_test(bringup_topology test/test_bringup_topology.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}
    TIMEOUT 60
  )

  # 麦轮运动学：IK/FK 互逆、里程计积分
  ament_add_pytest_test(kinematics test/test_kinematics.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}
    TIMEOUT 60
  )
endif()

ament_package()
