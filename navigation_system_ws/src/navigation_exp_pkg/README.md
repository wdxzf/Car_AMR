# 导航扩充包
基于 `move_base` 和自定义局部规划器的导航实验包。

## 相关包 - maptrans_toolkit
这个包提供了地图格式转化、离散化、切片分段发布等功能。


## 环境配置
假设你的设备中已经有了 ros1 环境，那么需要安装的额外的包如下：
```shell
sudo apt install ros-<ROS_DISTRO>-teb-local-planner 
suod apt install ros-<ROS_DISTRO>-costmap-2d 
sudo apt install ros-<ROS_DISTRO>-move-base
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
```

## 启动
一般导航模式使用：
```shell
roslaunch navigation_exp_pkg navigation_movebase.launch
```

如果你还准备了 `livox_ros_driver2`、`fast_lio_exp`、`map_trans_toolkit_pkg`，可以在 `navigation_other.launch` 的基础上继续组合完整系统。


## 导航完整架构
预处理：
1. livox_ros_driver2 订阅点云和IMU数据
2. fast_lio/laser_mapping 处理 点云 和 imu数据 并进行 SLAM
3. 扫描完成后 ctrl + c 中断，得到点云 pcd
4. 利用 maptrans_toolkit 中的工具将 pcd 转化为 pgm
5. 利用 maptrans_toolkit 中的工具把 pcd 转化为多个切片 (如果需要)
6. 设置对应 launch 中的参数，指定地图和点云路径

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
11. navigation_exp_pkg/move_base_navigation 进行导航
12. 运动控制模块订阅 /cmd_vel 进行移动
