cmake_minimum_required(VERSION 3.8)
project(tongyi_canopen_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ─── Dependencies ─────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)

# ─── Main executable ──────────────────────────────────────────────────────────
add_executable(tongyi_canopen_node
  src/tongyi_canopen_node.cpp
)

target_include_directories(tongyi_canopen_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(tongyi_canopen_node PUBLIC cxx_std_17)

ament_target_dependencies(tongyi_canopen_node
  rclcpp
  geometry_msgs
  nav_msgs
  std_msgs
  std_srvs
  tf2_ros
)

# ─── Install targets ──────────────────────────────────────────────────────────
install(TARGETS tongyi_canopen_node
  DESTINATION lib/${PROJECT_NAME}
)

# Launch files and config
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Include headers (for downstream packages that want to link against this)
install(DIRECTORY include/
  DESTINATION include
)

# Scripts: both available via  ros2 run tongyi_canopen_driver <script>
install(PROGRAMS
  scripts/setup_can0_500k.sh
  scripts/odom_echo.py
  DESTINATION lib/${PROJECT_NAME}
)

# ─── Tests ────────────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
