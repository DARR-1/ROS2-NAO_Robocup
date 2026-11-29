cmake_minimum_required(VERSION 3.8)
project(nao_action_module)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nao_lola_sensor_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/action_module.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  nao_lola_sensor_msgs
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp nao_lola_sensor_msgs)

ament_package()