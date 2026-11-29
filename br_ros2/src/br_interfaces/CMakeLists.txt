cmake_minimum_required(VERSION 3.8)
project(br_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LegHw.msg"
  "msg/LegState.msg"
  "msg/DriveState.msg"
  "msg/BodyState.msg"
  "msg/ClimbStatus.msg"
  "action/Climb.action"
  "action/NavigateTo.action"
  DEPENDENCIES std_msgs
)
ament_package()
