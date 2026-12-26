cmake_minimum_required(VERSION 3.28)
project(peach_estimators_terrain LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/Diagnostic.msg
  msg/Terrain.msg

  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(interfaces_cpp ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(elevation STATIC
  src/map.cpp
  src/projection.cpp
)
target_include_directories(elevation PUBLIC include)
target_compile_options(elevation PRIVATE -Wall -Wextra)
set_target_properties(elevation PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(terrain
  src/config.cpp
  src/main.cpp
  src/node.cpp
)
target_compile_options(terrain PRIVATE -Wall -Wextra)
target_link_libraries(terrain PRIVATE
  elevation
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${interfaces_cpp}
)

install(TARGETS terrain DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(elevation_tests
    test/map.cpp
    test/projection.cpp
  )
  target_link_libraries(elevation_tests elevation)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
