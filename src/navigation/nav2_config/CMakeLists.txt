cmake_minimum_required(VERSION 3.8)
project(nav2_config)

find_package(ament_cmake REQUIRED)

# ---------------------------------------------------------------------------
# Install config directory (nav2_params.yaml)
# ---------------------------------------------------------------------------
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# ---------------------------------------------------------------------------
# Install launch directory
# ---------------------------------------------------------------------------
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# ---------------------------------------------------------------------------
# Install maps directory (warehouse_phase0.yaml + .pgm)
# ---------------------------------------------------------------------------
install(
  DIRECTORY maps/
  DESTINATION share/${PROJECT_NAME}/maps
)

# ---------------------------------------------------------------------------
# Install bt_xml directory (BehaviorTree XML files)
# ---------------------------------------------------------------------------
install(
  DIRECTORY bt_xml/
  DESTINATION share/${PROJECT_NAME}/bt_xml
)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
