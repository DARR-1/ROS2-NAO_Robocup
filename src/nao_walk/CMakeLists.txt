cmake_minimum_required(VERSION 3.8)
project(nao_walk)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nao_lola_command_msgs REQUIRED)
find_package(nao_lola_sensor_msgs REQUIRED)

set(HTWK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/HTWKMotion)

add_library(htwk_walk STATIC
  src/htwk_adapter.cpp
  ${HTWK_DIR}/walking_engine.cpp
  ${HTWK_DIR}/ankle_balancer.cpp
  ${HTWK_DIR}/arm_controller.cpp
  ${HTWK_DIR}/kalman_filter.cpp
  ${HTWK_DIR}/kinematics/ForwardKinematic.cpp
  ${HTWK_DIR}/kinematics/InverseKinematics.cpp
  ${HTWK_DIR}/kinematics/Pose3D.cpp
  ${HTWK_DIR}/kinematics/PositionFeet.cpp
)

set_target_properties(htwk_walk PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(htwk_walk PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_include_directories(htwk_walk PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/htwk_shim
  ${HTWK_DIR}
  ${HTWK_DIR}/utils
  ${HTWK_DIR}/kinematics
  ${HTWK_DIR}/3rdparty/eigen
)

add_executable(walk_node
  src/walk_main.cpp
  src/walk_node.cpp
)

target_include_directories(walk_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(walk_node htwk_walk)

ament_target_dependencies(walk_node
  rclcpp
  geometry_msgs
  nav_msgs
  std_msgs
  tf2_ros
  nao_lola_command_msgs
  nao_lola_sensor_msgs
)

install(TARGETS walk_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
