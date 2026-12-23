cmake_minimum_required(VERSION 3.8)
project(autonomous_hardware)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

add_executable(drive_node src/drive_node.cpp src/motor_driver.cpp)
target_include_directories(drive_node PRIVATE include)
ament_target_dependencies(drive_node rclcpp geometry_msgs sensor_msgs nav_msgs)
target_link_libraries(drive_node Threads::Threads)
install(TARGETS drive_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motor_driver test/test_motor_driver.cpp src/motor_driver.cpp)
  target_include_directories(test_motor_driver PRIVATE include)
  target_link_libraries(test_motor_driver Threads::Threads
    -Wl,--wrap=open,--wrap=close,--wrap=ioctl,--wrap=write)
endif()

ament_package()
