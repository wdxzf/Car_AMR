# Fast_lio 建图
基于开源项目 [fast_lio](https://github.com/hku-mars/FAST_LIO.git) 和 [fast_lio_localization](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION.git) 开发集成到一个包中。
  
功能包括 SLAM 建图，重定位 和 MID-360 imu 数据方向处理。

相对于原 fast_lio 和 fast_lio_localization 包，这个包的主要修改有：
1. 添加 imu 数据方向处理，根据雷达配置文件修改 imu 数据的方向（参见 scripts/imu_fixer.py）
2. 将 localization 部分合并到一个包中（参考 scripts/global_localization.py 和 scripts/transform_fusion.py）
3. 将 global_localization.py 进行修改，使得地图和位置的初始化不再有固定顺序（参见 scripts/global_localization2.py）
4. 用 C++ 重构 global_localization2.py ，写成新节点 global_localization（源码参见 src/localization.cpp）
5. 添加节点 pcd_reader 和对应的 launch 文件用于读取 pcd 文件，可以在 vscode 的 pcd-viewer 加载不动的情况下直接用 rviz 来查看（节点名 pcd_reader, 源码参见 src/pcd_reader.cpp）

## 环境配置
可以直接参考 fast_lio 和 fast_lio_localization 中 README.md 的环境配置。

需要的库有 pcl , eigen , livox_ros_driver2 , ros-numpy , open3d
```shell
sudo apt install ros-<ROS_DISTRO>-ros-numpy
sudo apt install ros-<ROS_DISTRO>-pcl-ros 

sudo apt install libeigen3-dev
sudo apt install libpcl-dev

pip3 install open3d
```

## 编译
进入工作空间后直接编译:
```shell
source /opt/ros/<ROS_DISTRO>/setup.bash
catkin_make
```


## 参数配置
打开 [config/mid360.yaml] ，并设置接收的话题。  
如果雷达倒置，则设置`imu_topic`为：
```yaml
imu_topic:  "/livox/imu2"
``` 

## 启动
编译完成后偶加载环境：
```shell
source devel/setup.bash
```

如果要进行建图，则启动 [mapping_mid360.launch](launch/mapping_mid360.launch)
```shell
roslaunch fast_lio mapping_mid360.launch
```
程序终止后 pcd 文件会保存到包中的`PCD`目录下。

在已经有先验地图的情况下，设置 [localization.launch](launch/localization.launch) 中的点云路径并执行它
```shell
roslaunch fast_lio localization.launch
```
点云路径对应：
```xml
<arg name="map" default="$(find fast_lio)/PCD/scans719.pcd" />
```
如果启动点不在对应 PCD 扫描的起始位置，则找到 [publish_initial_pose.py](scripts/publish_initial_pose.py) 并调整里面的位姿数值。

额外功能：查看 pcd 文件，调整 [pcd_reader.launch](launch/pcd_reader.launch) 中的路径并启动它
```shell
roslaunch fast_lio pcd_reader.launch
```

调整extrinsic_parameter" : {
  "roll": 0.0,  横滚
  "pitch": 15.0, 俯仰
  "yaw": 0.0, 航向
  "x": 0,   平移（位置）
  "y": 0,
  "z": 0
}后先去RVIZ看雷达是否是正的，点有没有漂到天上去 roslaunch livox_rods_driver2 rviz_MID360.launch

建完图之后ctrl + c就会保存

