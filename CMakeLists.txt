cmake_minimum_required(VERSION 3.8)
project(hokuyo3d)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS system chrono serialization)

add_executable(hokuyo3d_node src/hokuyo3d.cpp)
target_include_directories(hokuyo3d_node PRIVATE include ${Boost_INCLUDE_DIRS})
target_link_libraries(hokuyo3d_node ${Boost_LIBRARIES})
ament_target_dependencies(hokuyo3d_node rclcpp sensor_msgs)

install(TARGETS hokuyo3d_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)

ament_package()
