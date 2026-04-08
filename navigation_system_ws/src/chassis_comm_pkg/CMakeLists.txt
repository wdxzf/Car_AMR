cmake_minimum_required(VERSION 2.8.3)
project(chassis_comm_pkg)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  geometry_msgs
  message_generation
  nav_msgs
  nav_msgs
  roscpp
  serial
  roslib
  rospy
  sensor_msgs
  std_msgs
  tf
)

# ulimit -c unlimited
# ssh firefly@192.168.1.76
add_compile_options(-g -std=c++11)    #-g -> core dumped

catkin_package(
  #INCLUDE_DIRS include
  #LIBRARIES chassis_comm_pkg
  #CATKIN_DEPENDS geometry_msgs message_generation nav_msgs nav_msgs roscpp roslib rospy sensor_msgs std_msgs tf
  #DEPENDS system_lib
)

# defind robot status massage
# command atkin_make -DCATKIN_WHITELIST_PACKAGES="new_msg"
include_directories(include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
include_directories(include/${PROJECT_NAME})
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/..)

add_executable(chassis_comm_node
  ../Algorithm/math/fast_math.cpp
  ../Algorithm/geometry/quaternion_solution.cpp
  src/chassis_comm.cpp
  src/core/chassis_core.cpp
  src/protocol/chassis_protocol.cpp
  src/io/serial_transport.cpp
  src/app/chassis_service.cpp
)
target_link_libraries(chassis_comm_node ${catkin_LIBRARIES})
