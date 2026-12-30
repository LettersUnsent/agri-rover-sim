cmake_minimum_required(VERSION 3.16)
project(agri_rover_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CropObservation.msg"
  "msg/CropObservationArray.msg"
  "msg/ObstacleInfo.msg"
  "msg/ObstacleArray.msg"
  "msg/RoverTelemetry.msg"
  "msg/WorldStatus.msg"
  "srv/ManageObstacle.srv"
  "srv/SetControlMode.srv"
  "srv/TriggerWorldEvent.srv"
  "action/InspectGreenhouse.action"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
