# 雷达驱动
这只是一个说明包，如果要使用请去下载原项目包

原项目： https://github.com/Livox-SDK/livox_ros_driver2


## 环境配置

Livox SDK2:
```shell
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd ./Livox-SDK2/
mkdir build
cd build
cmake .. && make -j
sudo make install
```
pcl-ros:
```shell
sudo apt-get install ros-<ROS_DISTRO>-pcl-ros
```

## 编译
进入包目录后执行 build.sh
```shell
sudo chmod  +x build.sh
./build.sh ROS1
```

## 参数调节
打开 [`config/MID360_config.json`](config/MID360_config.json)
- 设置`lidar_configs`下的安装位姿。
- 设置`lidar_configs`下的 ip 为雷达 ip (可以通过 livox_viewer 查看或设置)
- 设置`host_net_info`下的 ip 为本机 ip (直连时为对应有线连接上的 ip)

打开 `launch_ROS1` 下的 [`msg_MID360.launch`](launch_ROS1/msg_MID360.launch) 和  [`rviz_MID360.launch` ](launch_ROS1/rviz_MID360.launch)
- 设置`xfer_format`，为 0 则发布通用格式(pointcloud2)，为  1 则发布 livox 格式(CustomMsg.msg)

## 启动
启动并可视化：
```shell
roslaunch livox_ros_driver2 rviz_MID360.launch
```

仅仅启动并发布 fast_lio 接收的格式，不进行可视化:
```shell
roslaunch livox_ros_driver2 msg_MID360.launch
```



