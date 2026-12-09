cmake_minimum_required(VERSION 3.16)
project(nao_bhuman_motion CXX)

# B-Human's Motion thread (walk, odometry, fall detection, get-up) built as a
# library, see README.md.

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  # Without NDEBUG, B-Human's debug output needs a message queue this package
  # does not set up. Release is also what B-Human runs on the robot.
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# The NAO v6 has an Intel Atom E3845 (Silvermont). Code built for it also runs
# on any desktop x86-64 CPU, so the same build works for Webots on the PC.
# Set to "" to use the compiler's default target instead.
set(NAO_BHUMAN_ARCH_FLAGS "-march=silvermont;-mtune=silvermont;-mrdrnd" CACHE STRING
    "Target CPU flags for the B-Human code")

# ament is optional so the library and the check can also be built with plain
# CMake on a machine without ROS 2.
find_package(ament_cmake QUIET)
find_package(Eigen3 3.4 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)

set(BHUMAN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/bhuman)
set(BHUMAN_SRC_DIR ${BHUMAN_DIR}/Src)
include(cmake/bhuman_sources.cmake)

# Settings shared by everything that compiles or includes B-Human code. Same
# configuration as B-Human's own NAO build (Make/CMake/CMakeLists.txt):
#  - LINUX selects the Linux platform code.
#  - TARGET_ROBOT + NDEBUG (from the Release build type) compile out B-Human's
#    debug drawings, plots and debug requests, as on B-Human's robots.
#  - __extern_always_inline works around glibc headers with clang.
add_library(bhuman_settings INTERFACE)
target_include_directories(bhuman_settings INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${BHUMAN_SRC_DIR}>
  $<BUILD_INTERFACE:${BHUMAN_SRC_DIR}/Libs>
)
target_include_directories(bhuman_settings SYSTEM INTERFACE
  $<BUILD_INTERFACE:${BHUMAN_DIR}/Util/GameController/include>)
target_compile_definitions(bhuman_settings INTERFACE LINUX TARGET_ROBOT __extern_always_inline=inline)
target_compile_options(bhuman_settings INTERFACE ${NAO_BHUMAN_ARCH_FLAGS})
target_link_libraries(bhuman_settings INTERFACE Eigen3::Eigen Threads::Threads)

# B-Human's sources do not include everything they use: they rely on the
# precompiled headers of its build (Make/CMake/MathBase.cmake for the Libs,
# Make/CMake/B-Human.cmake for Modules, Representations and Tools). The same
# headers are precompiled here, which also keeps the build fast.
set(BHUMAN_LIBS_PCH
  [["MathBase/BHMath.h"]]
  [["MathBase/Eigen.h"]]
  [["MathBase/RingBufferWithSum.h"]])
set(BHUMAN_PCH ${BHUMAN_LIBS_PCH}
  [["Debugging/DebugDrawings.h"]]
  [["Framework/Module.h"]]
  [["Math/Eigen.h"]]
  [["Math/Boundary.h"]]
  [["Math/Geometry.h"]]
  [["Math/Pose3f.h"]]
  [["Streaming/MessageQueue.h"]]
  [["Tools/Math/Transformation.h"]]
  <algorithm>
  <list>
  <sstream>)

set(BHUMAN_LIBS_SOURCES ${BHUMAN_MOTION_SOURCES})
list(FILTER BHUMAN_LIBS_SOURCES INCLUDE REGEX "/Src/Libs/")
set(BHUMAN_APP_SOURCES ${BHUMAN_MOTION_SOURCES})
list(FILTER BHUMAN_APP_SOURCES EXCLUDE REGEX "/Src/Libs/")

add_library(bhuman_libs_obj OBJECT ${BHUMAN_LIBS_SOURCES})
target_precompile_headers(bhuman_libs_obj PRIVATE ${BHUMAN_LIBS_PCH})

add_library(bhuman_app_obj OBJECT
  ${BHUMAN_APP_SOURCES}
  src/bhuman_glue/JointAnglePredictorStub.cpp
  src/bhuman_glue/Platform.cpp
  src/bhuman_glue/Runtime.cpp)
target_precompile_headers(bhuman_app_obj PRIVATE ${BHUMAN_PCH})

foreach(t bhuman_libs_obj bhuman_app_obj)
  target_link_libraries(${t} PUBLIC bhuman_settings)
  set_target_properties(${t} PROPERTIES POSITION_INDEPENDENT_CODE ON)
  # Vendored third-party code: do not drown the build log in its warnings.
  target_compile_options(${t} PRIVATE -w)
endforeach()

add_library(bhuman_motion STATIC
  $<TARGET_OBJECTS:bhuman_libs_obj>
  $<TARGET_OBJECTS:bhuman_app_obj>)
target_link_libraries(bhuman_motion PUBLIC bhuman_settings)

# Modules register themselves through static constructors (MAKE_MODULE), so
# every object file of the library must be linked, even if nothing refers to
# it. Consumers link through this target. ($<LINK_LIBRARY:WHOLE_ARCHIVE> would
# need CMake 3.24; ROS 2 Humble's Ubuntu 22.04 ships 3.22.)
add_library(bhuman_motion_whole INTERFACE)
target_link_libraries(bhuman_motion_whole INTERFACE
  -Wl,--whole-archive bhuman_motion -Wl,--no-whole-archive)

add_executable(bhuman_motion_check src/bhuman_motion_check.cpp)
target_link_libraries(bhuman_motion_check PRIVATE bhuman_motion_whole)

add_executable(bhuman_motion_selftest src/bhuman_motion_selftest.cpp)
target_link_libraries(bhuman_motion_selftest PRIVATE bhuman_motion_whole)

install(TARGETS bhuman_motion_check bhuman_motion_selftest DESTINATION lib/${PROJECT_NAME})

# The ROS 2 node, only when building in a ROS 2 workspace.
if(ament_cmake_FOUND)
  find_package(rclcpp REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(nao_lola_sensor_msgs REQUIRED)
  find_package(nao_lola_command_msgs REQUIRED)
  find_package(nao_interfaces REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(tf2_ros REQUIRED)
  add_executable(bhuman_motion_node src/bhuman_motion_node.cpp)
  target_link_libraries(bhuman_motion_node PRIVATE
    bhuman_motion_whole
    rclcpp::rclcpp
    ament_index_cpp::ament_index_cpp
    ${nao_lola_sensor_msgs_TARGETS}
    ${nao_lola_command_msgs_TARGETS}
    ${nao_interfaces_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    tf2_ros::tf2_ros)
  install(TARGETS bhuman_motion_node DESTINATION lib/${PROJECT_NAME})
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
endif()
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
# B-Human's parameters (Config/...), found by the runtime as <this dir>/Config.
install(DIRECTORY third_party/bhuman/Config DESTINATION share/${PROJECT_NAME}/bhuman)

include(CTest)
if(BUILD_TESTING)
  add_test(NAME bhuman_motion_graph
           COMMAND bhuman_motion_check ${CMAKE_CURRENT_SOURCE_DIR}/config/motion_threads.cfg)
  add_test(NAME bhuman_motion_selftest
           COMMAND bhuman_motion_selftest ${BHUMAN_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/config/motion_threads.cfg)
endif()

if(ament_cmake_FOUND)
  ament_package()
endif()
