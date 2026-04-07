cmake_minimum_required(VERSION 3.14)  # 提升版本以支持现代 CMake 特性
project(navigation_exp_pkg)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 查找 ROS 依赖
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  message_runtime
  roscpp
  rospy
  sensor_msgs
  std_msgs
  tf
  tf2_ros
)

# 配置 catkin 包
catkin_package(
  CATKIN_DEPENDS
    geometry_msgs
    message_runtime
    roscpp
    rospy
    sensor_msgs
    std_msgs
    tf
    tf2_ros
)

# 包含目录
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

#########################################
# 添加python脚本
catkin_install_python(PROGRAMS
  scripts/cr_test.py
  scripts/navigation_simulate.py
  scripts/cmd_controller.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
