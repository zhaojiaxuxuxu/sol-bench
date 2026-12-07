cmake_minimum_required(VERSION 3.8)
project(ankle_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AnkleSensorState.msg"
  "msg/MotorCommand.msg"
  "msg/MotorState.msg"
  "msg/GaitState.msg"
  "msg/PhaseResult.msg"
  "msg/GaitComparison.msg"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
