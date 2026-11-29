cmake_minimum_required(VERSION 3.20)
project(nao_vision)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)


add_executable(line_detector src/line_detector.cpp)

target_include_directories(line_detector PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(line_detector
  ${OpenCV_LIBS}
)

ament_target_dependencies(line_detector
  rclcpp
  sensor_msgs
  sensor_msgs
  OpenCV
  tf2
  tf2_ros
  tf2_geometry_msgs
  geometry_msgs
)

add_executable(color_ball_detector src/color_ball_detector.cpp)

target_include_directories(color_ball_detector PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(color_ball_detector
  ${OpenCV_LIBS}
)

ament_target_dependencies(color_ball_detector
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
  tf2
  tf2_ros
  tf2_geometry_msgs
)

install(
  TARGETS
    line_detector
    color_ball_detector
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()