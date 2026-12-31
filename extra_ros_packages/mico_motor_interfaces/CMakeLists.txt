cmake_minimum_required(VERSION 3.5)
project(mico_motor_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotorCommand.msg"
  "msg/DualMotorCommand.msg"
  "msg/MotorStatus.msg"
  "msg/DualMotorStatus.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
