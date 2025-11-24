cmake_minimum_required(VERSION 3.8)
project(gnss_fixed_viewer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ublox_msgs REQUIRED)

# Add executable
add_executable(gnss_fixed_viewer_node src/gnss_fixed_viewer.cpp)

# Include directories
target_include_directories(gnss_fixed_viewer_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# Link dependencies
ament_target_dependencies(gnss_fixed_viewer_node
  rclcpp
  sensor_msgs
  ublox_msgs
)

# Install targets
install(TARGETS gnss_fixed_viewer_node
  DESTINATION lib/${PROJECT_NAME})

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
