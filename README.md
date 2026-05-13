## 模块划分

- F103RCt6_DIff:底层驱动模块
- navigation_system_ws:上层ROS模块
- ros_web_gui_app:上层web模块

目前工程：三维点云地图做定位，二维地图做路径规划


## 下面是平时接触的一些思路

### 参考链接
一些其他开源工程的参考链接：
[运动控制](https://github.com/GaohaoZhou-ops/Mixed-Navigation/blob/main/mixed_nav/resources/README-CN.md)
[SLAM](https://github.com/zm0612)
[进阶web](https://gitee.com/AlEX_2473/ros_web_gui_app/tree/main) 
[传递拓扑地图信息](https://github.com/chengyangkj/topology_msgs)
[icp 入机器人运动学（kinematic constraints）模型约束 来提高估计精度](https://github.com/PRBonn/kinematic-icp)
[2D重定位](https://github.com/SCAU-RM-NAV/rm2023_auto_sentry_ws)piddl用点用 不如用cartographer纯定位模式
[ROS2 web](https://github.com/lovelyyoshino/RVIZ-RQT-VISUAL?tab=readme-ov-file)
https://bbs.robomaster.com/article/803727
[建图](https://github.com/Yancey2023/small_point_lio)
[上一个工程的LIO部分](https://github.com/hku-mars/VoxelMap)

### 一些思路

LIO部分用的是voxelmap，没必要从fastlivo2拿LIO部分
IESKF
Hybrid A*
化TCP接口机器人管理平台、HTTP接口、rosbridge接口

算法这玩意最好和ROS解耦，ROS层持有其他模块的指针，写回调拿传感器数据 类似cartor 通讯层和算法层解耦

依赖定位作导航 走固定路线 无避障
膨胀层比较费CPU 性能优化：优化路径规划算法，减少膨胀层计算量 路径规划算力消耗过大
RV1126b
降低规划频率可以降低cpu占比：尽量少路径规划，开始规划一次，后续线路出现异常在重新规划

** 回环检测（Loop Closure）在 SLAM 中的作用 **：回环检测的作用是当机器人回到之前的地方时，能够识别出这一点，并利用这个信息来修正机器人位置和地图，减少累积误差（即 漂移）。回环检测可以显著提高地图的精度，尤其在长时间运行的情况下，能够有效减少由于传感器噪声或计算误差引起的定位漂移。

fastlio2缺点：
1. eskf激光里程计不好用，非标量产有难题
2. ikdtree效率太低，还有bug，多线程异常
3. 没有回环检测，加图优化

前段里程计 后端回环检测 图优化 z轴找平

算法优化：vector array 的效率比较，栈的操作优化，考虑指令并行优化
全局无初始位姿重定位 5秒左右，用描述子会快点
重定位落地：人工给初始位置范围 + 匹配
室外或厂区需要GPS对z轴约束
室外用禾赛的雷达
eskf + ndt组合导航
建议各自一个ros master 跨机socket或者别的rosbridge(网络桥接)

imu 轮速计 激光里程计 三个融合 误差大的直接被优化
建图 定位 路径规划 运控 标定

ROS2的录包功能有bug，占用的空间会随着时间变长远远大于数据的容量

通过匹配度去判断定位丢失
IMU 在 前端定位 中提供 初始位姿 和 运动信息，如果有 IMU 的数据，可以节省大量的计算和时间

目标：双核能跑工业级的实时定位
cartographer hector
开源大部分是 imu融合或滤波的这个适合无人车或汽车，如果是上小型无人车，要做轮速计和imu融合滤波的
mid360噪声有点大，在室外雷达点云有很多零点，实际可用点数比avia少太多了，室内近距离点云也不行,近端回吸噪点严重
nav2太冗余了，直接用激光导航避障更灵活
直接改源码，不是按插件什么来的，后端专门有个观测器和控制器处理跟踪问题
路径规划 居中规划和沿边规划
小车的话要以车体为中心，不然IMU和雷达 雷达和车体 车体和IMU 外参太多了
有人写过hybrida星的插件么 用于movebase的global planner(有开源)
NDT_OMP(点云匹配的雷达定位算法)
robot_localization的EKF将Fast_lio2里程计与车轮里程计和IMU融合发布
EKF（扩展卡尔曼滤波）
ROS2有局域网广播风暴，会堵塞程序
室外车IMU推荐超核的
雷达单独跑定位节点，不参与定位，参与的话标定的工作量很大

@ゞ一往无前ゞ 前端icp匹配不是优化一个最终位姿，而是优化一条加速度模型的轨迹。然后依照这个轨迹去畸变后的点云的进行icp匹配的误差最小。
感觉fast lio2本身框架问题比较大
比如fastlio2就是找最近的5个点构建平面进行icp，
如果是mid360，5个点均匀分布，平面会构建的很标准。
但是如果是线扫雷达，5个点可能就是一条线上紧挨的5个点，那构建的平面误差就很大。
路径规划可以用强化学习落地，强化学习可以做路径规划，可以找调度

LIO = 激光 + IMU 融合
宇树雷达没做动平衡
规划和运控自己写，这个和机械结构适配太高了，将move_base重写完
ros2的DDS有隐藏开销
