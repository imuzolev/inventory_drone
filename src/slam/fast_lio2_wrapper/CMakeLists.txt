cmake_minimum_required(VERSION 3.8)
project(fast_lio2_wrapper)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── ament dependencies ────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# px4_msgs may not be available in CI — find optionally
find_package(px4_msgs QUIET)

# ── Python package ────────────────────────────────────────────────────────
ament_python_install_package(${PROJECT_NAME})

# ── Python node entry points ──────────────────────────────────────────────
install(PROGRAMS
  fast_lio2_wrapper/imu_adapter_node.py
  fast_lio2_wrapper/slam_pose_bridge_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# ── Install launch and config directories ─────────────────────────────────
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# ── Testing ───────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
