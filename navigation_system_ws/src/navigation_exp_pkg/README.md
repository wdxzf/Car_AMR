# 导航扩充包
基于 teb_local_planner ， costmap_2d 和 move_base 实现的导航包。

支持在无向图中导航和在平面地图中导航。

## 相关包 - maptrans_toolkit
这个包提供了地图格式转化、离散化、切片分段发布等功能。


## 环境配置
假设你的设备中已经有了 ros1 环境，那么需要安装的额外的包如下：
```shell
sudo apt install ros-<ROS_DISTRO>-teb-local-planner 
suod apt install ros-<ROS_DISTRO>-costmap-2d 
sudo apt install ros-<ROS_DISTRO>-move-base
sudo apt install libboost-graph-dev
```

## 编译
进入工作空间目录中，然后直接编译：
```shell
source /opt/ros/<ROS_DISTRO>/setup.bash
catkin_make
```

## 参数调节
参考 [params](params) 目录下的参数文件。

## 模拟
如果没有硬件或者不方便使用硬件，可以先使用仿真节点：
```shell
source /opt/ros/<ROS_DISTRO>/setup.bash
source devel/setup.bash
roslaunch navigation_exp_pkg simulation_movebase.launch
# 或者
roslaunch navigation_exp_pkg simulation_graph.launch



## 启动
本程序自己实现了两个节点来在无向图中进行导航，两个节点的代码参见 [src](src) 目录下的cpp源码文件。

如果要启动这两个节点，执行以下命令：
```shell
roslaunch navigation_exp_pkg navigation_graph.launch
```

其中需要准备的接口有：
- /node_graph 话题通过 MarkerArray 的数据格式发布无向图, 可以调用 maptrans_toolkit 中的 get_graph_from_img.py 或 get_graph_from_traj.py 得到无向图文件，并用 node_graph_loader 节点进行发布。
- /local_map 话题, 发布实时扫描到的局部地图

除此之外本程序还提供了一般的 move_base 启动接口：
``` shell
roslaunch navigation_exp_pkg move_base_navigation.launch
``` 

如果你还准备了`livox_ros_driver2``fast_lio_exp``maptans_toolkit`的话还可以快捷启动整个完整的导航系统：
``` shell
roslaunch navigation_exp_pkg navigation_system_graph.launch
# 或者
roslaunch navigation_exp_pkg navigation_system_map.launch
```


## 导航完整架构
预处理：
1. livox_ros_driver2 订阅点云和IMU数据
2. fast_lio/laser_mapping 处理 点云 和 imu数据 并进行 SLAM
3. 扫描完成后 ctrl + c 中断，得到点云 pcd
4. 利用 maptrans_toolkit 中的工具将 pcd 转化为 pgm
5. 利用 maptrans_toolkit 中的工具将 pgm 转化为 graph
6. 利用 maptrans_toolkit 中的工具将 pcd 转化为 graph (对于多层空间)
8. 利用 maptrans_toolkit 中的工具把 pcd 转化为多个切片 (如果需要) 
7. 设置 navigation_system_graph.launch 或者 navigation_system_map.launch 中的参数，指定地图和点云路径

运行时：
1. livox_ros_driver2 发布 点云 和 IMU
2. fast_lio/laser_mapping 处理 点云 和 imu数据 并进行 SLAM
3. pcl_ros/pcd_publisher 或者 maptrans_toolkit/pcd_loader 发布先验点云
4. fast_lio/localiztion 根据 SLAM 和 先验地图进行重定位
5. fast_lio/publish_init_pose 进行位置初始化
6. fast_lio/transform_fusion 进行位姿处理
7. maptrans_toolkit/pc_accumulate 将点云多帧叠加增加密度
8. maptrans_toolkit/pc_to_elevation 将点云转换为高程图
9. maptrans_toolkit/elevation_to_ocpmap 将高程图转换为平面地图
10. maptrans_toolkit/ocpmap_to_laserscan 将平面地图转换为激光扫描
11. navigation_exp_pkg/graph_navigation 或者 navigation_exp_pkg/move_base_navigation 进行导航
12. 运动控制模块订阅 /cmd_vel 进行移动