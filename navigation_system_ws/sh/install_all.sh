#!/bin/bash
set -e

echo "=============================================="
echo "  FAST_LIO + Navigation + MapTrans Toolkit    "
echo "         一键环境依赖安装脚本 install_all.sh   "
echo "=============================================="

# -------------------------------
# 检测 ROS 版本
# -------------------------------
if [ -z "$ROS_DISTRO" ]; then
    echo "未检测到 ROS 环境，请先执行："
    echo "source /opt/ros/<ROS_DISTRO>/setup.bash"
    exit 1
fi

echo "检测到 ROS 版本：$ROS_DISTRO"
echo "开始安装依赖..."

# -------------------------------
# 更新软件源
# -------------------------------
sudo apt update

# -------------------------------
# FAST_LIO 依赖
# -------------------------------
echo "安装 FAST_LIO 依赖..."

sudo apt install -y \
    ros-$ROS_DISTRO-ros-numpy \
    ros-$ROS_DISTRO-pcl-ros \
    libeigen3-dev \
    libpcl-dev

pip3 install open3d numpy

# -------------------------------
# livox_ros_driver2（如果有）
# -------------------------------
sudo apt install -y ros-$ROS_DISTRO-livox-ros-driver2 || true

# -------------------------------
# Navigation 依赖
# -------------------------------
echo "安装 navigation_exp_pkg 的依赖..."

sudo apt install -y \
    ros-$ROS_DISTRO-teb-local-planner \
    ros-$ROS_DISTRO-costmap-2d \
    ros-$ROS_DISTRO-move-base \
    libboost-graph-dev

# -------------------------------
# MapTrans Toolkit 依赖
# -------------------------------
echo "安装 maptrans_toolkit 依赖..."

sudo apt install -y \
    ros-$ROS_DISTRO-grid-map \
    ros-$ROS_DISTRO-grid-map-core \
    ros-$ROS_DISTRO-grid-map-cv \
    ros-$ROS_DISTRO-grid-map-ros \
    libyaml-cpp-dev \
    libopencv-dev

pip3 install opencv-python PyYAML

# -------------------------------
# 额外常用工具
# -------------------------------
sudo apt install -y \
    python3-pip \
    ros-$ROS_DISTRO-tf2-ros \
    ros-$ROS_DISTRO-tf2-tools \
    ros-$ROS_DISTRO-rviz \
    ros-$ROS_DISTRO-rqt \
    ros-$ROS_DISTRO-robot-state-publisher \
    ros-$ROS_DISTRO-joint-state-publisher

# -------------------------------
# 完成
# -------------------------------
echo "=============================================="
echo "所有依赖安装完成！！"
echo "请进入 ROS 工作空间执行："
echo "  source /opt/ros/$ROS_DISTRO/setup.bash"
echo "  catkin_make"
echo "=============================================="
