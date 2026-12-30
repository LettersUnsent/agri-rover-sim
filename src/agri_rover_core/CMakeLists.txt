cmake_minimum_required(VERSION 3.16)
project(agri_rover_core)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(agri_rover_interfaces REQUIRED)

add_library(agri_rover_lib STATIC
  src/diff_drive_model.cpp
  src/greenhouse_world.cpp
  src/pure_pursuit.cpp
  src/obstacle_avoidance.cpp
  src/grid_astar.cpp
)
target_include_directories(agri_rover_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(greenhouse_sim_node src/greenhouse_sim_node.cpp)
target_link_libraries(greenhouse_sim_node agri_rover_lib)
ament_target_dependencies(greenhouse_sim_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  std_srvs
  visualization_msgs
  tf2
  tf2_ros
  agri_rover_interfaces
)

add_executable(row_inspector_node src/row_inspector_node.cpp)
target_link_libraries(row_inspector_node agri_rover_lib)
ament_target_dependencies(row_inspector_node
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  agri_rover_interfaces
)

install(TARGETS
  greenhouse_sim_node
  row_inspector_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_kinematics_lidar test/test_kinematics_lidar.cpp)
  if(TARGET test_kinematics_lidar)
    target_link_libraries(test_kinematics_lidar agri_rover_lib)
  endif()

  ament_add_gtest(test_planner_avoidance test/test_planner_avoidance.cpp)
  if(TARGET test_planner_avoidance)
    target_link_libraries(test_planner_avoidance agri_rover_lib)
  endif()
endif()

ament_package()
