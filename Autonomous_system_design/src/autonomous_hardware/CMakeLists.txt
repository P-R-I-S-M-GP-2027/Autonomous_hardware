cmake_minimum_required(VERSION 3.8)
project(autonomous_hardware)

# C++17 is required for std::clamp and other language features used
# by our hardware interface implementation.
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ROS 2 dependencies.
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

find_package(Threads REQUIRED)

# ------------------------------------------------------------
# Library 1: I2C motor driver
# ------------------------------------------------------------
add_library(autonomous_motor_driver SHARED
  src/motor_driver.cpp
)

target_include_directories(autonomous_motor_driver
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(autonomous_motor_driver
  PRIVATE
    Threads::Threads
)

# ------------------------------------------------------------
# Library 2: ROS 2 differential-drive hardware interface
# ------------------------------------------------------------
add_library(autonomous_diffdrive_hardware SHARED
  src/diffdrive_hardware.cpp
  src/wheel.cpp
)

target_include_directories(autonomous_diffdrive_hardware
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(autonomous_diffdrive_hardware
  PUBLIC
    hardware_interface
    pluginlib
    rclcpp
  rclcpp_lifecycle
)

# The hardware interface uses the I2C driver.
target_link_libraries(autonomous_diffdrive_hardware
  PUBLIC
    autonomous_motor_driver
)

# ------------------------------------------------------------
# Installation
# ------------------------------------------------------------
install(
  TARGETS
    autonomous_motor_driver
    autonomous_diffdrive_hardware
  EXPORT ${PROJECT_NAME}-targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

# Make controller parameters available to launch files from the package share.
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Export the hardware plugin library and its dependencies.
ament_export_libraries(autonomous_diffdrive_hardware)

ament_export_targets(
  ${PROJECT_NAME}-targets
  HAS_LIBRARY_TARGET
)

ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

# Register the ros2_control hardware plugin description.
pluginlib_export_plugin_description_file(
  hardware_interface
  autonomous_hardware.xml
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motor_driver test/test_motor_driver.cpp src/motor_driver.cpp)
  target_include_directories(test_motor_driver PRIVATE include)
  target_link_libraries(test_motor_driver Threads::Threads
    -Wl,--wrap=open,--wrap=close,--wrap=ioctl,--wrap=write)
endif()

ament_package()
