cmake_minimum_required(VERSION 3.10)
project(nao_actions)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nao_action_module REQUIRED)
find_package(nao_lola_command_msgs REQUIRED)
find_package(nao_lola_sensor_msgs REQUIRED)
find_package(nao_action_module REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nao_interfaces REQUIRED)

# El ejecutable: nombre, y todos los .cpp que lo forman
add_executable(action_manager
  src/action_manager.cpp
)

target_include_directories(action_manager PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(action_manager
  rclcpp
  rclcpp_action
  nao_action_module
  nao_lola_command_msgs
  nao_lola_sensor_msgs
  nao_interfaces
  geometry_msgs
  std_msgs)

target_link_libraries(action_manager
    nlohmann_json::nlohmann_json
)

# Instalar el ejecutable (sin esto, ros2 run no lo encuentra)
install(TARGETS action_manager
  DESTINATION lib/${PROJECT_NAME})

# Instalar los launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()