cmake_minimum_required(VERSION 3.8)
project(nao_walk)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(walk_node
  src/walk_main.cpp
  src/walk_node.cpp
  src/htwk_adapter.cpp
)

target_include_directories(walk_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(walk_node rclcpp geometry_msgs)

install(TARGETS walk_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY third_party/HTWKMotion/
  DESTINATION share/${PROJECT_NAME}/third_party/HTWKMotion
)

ament_package()
