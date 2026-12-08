cmake_minimum_required(VERSION 3.8)
project(robstride_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(ankle_interfaces REQUIRED)

add_executable(robstride_driver_node
  src/robstride_driver_node.cpp
  ../robstride_ros_sample/src/motor_cfg.cpp
)

target_include_directories(robstride_driver_node PRIVATE
  include
  ../robstride_ros_sample/include
)

ament_target_dependencies(robstride_driver_node rclcpp rcl_interfaces ankle_interfaces)

add_executable(sol_tracking_native src/sol_tracking.cpp)
ament_target_dependencies(sol_tracking_native rclcpp ankle_interfaces)
if(BUILD_TESTING)
  enable_testing()
  add_executable(sol_tracking_test test/sol_tracking_test.cpp)
  target_compile_options(sol_tracking_test PRIVATE -UNDEBUG)
  add_test(NAME sol_tracking_core COMMAND sol_tracking_test "${CMAKE_CURRENT_BINARY_DIR}/tracking-test-output")
endif()

install(TARGETS robstride_driver_node sol_tracking_native
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
