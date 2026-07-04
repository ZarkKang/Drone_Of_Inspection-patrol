cmake_minimum_required(VERSION 2.8.3)
project(precision_landing)

set(CMAKE_BUILD_TYPE "Release")
add_compile_options(-std=c++14)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  cv_bridge
  quadrotor_msgs
)

find_package(OpenCV REQUIRED)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(precision_landing_node src/precision_landing_node.cpp)
add_dependencies(precision_landing_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(precision_landing_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(usb_camera_node src/usb_camera_node.cpp)
add_dependencies(usb_camera_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(usb_camera_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)
