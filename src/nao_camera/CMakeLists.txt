cmake_minimum_required(VERSION 3.20)
project(nao_camera)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(camera_top_node src/camera_top_node.cpp)
add_executable(camera_bottom_node src/camera_bottom_node.cpp)

foreach(target camera_top_node camera_bottom_node)
  target_link_libraries(${target}
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    cv_bridge::cv_bridge
    ${OpenCV_LIBS}
  )
  target_include_directories(${target} PRIVATE ${OpenCV_INCLUDE_DIRS})
endforeach()

install(TARGETS camera_top_node camera_bottom_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()