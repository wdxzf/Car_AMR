# chassis_comm_pkg

`chassis_comm_pkg` 是这个工作空间里的底盘通信包，主要负责通过串口和底层单片机通信，并在 ROS 中发布底盘里程计、电压和 IMU 数据，同时接收 `cmd_vel` 控制指令下发到底盘。

这个包里还混合了导航、建图、可视化、相机、激光雷达、Autoware、RTAB-Map 等启动文件。对当前工程来说，最核心的功能仍然是底盘串口通信。

## 目录说明

- `src/chassis_comm.cpp`
  底盘串口通信主节点 `chassis_comm_node`。
- `launch/include/base_serial.launch`
  最小底盘串口启动入口。
- `launch/Car_base.launch`
  对 `base_serial.launch` 的简单封装，适合只启动底盘。
- `launch/chassis_comm.launch`
  在底盘串口基础上，额外拉起模型显示、EKF、导航相关组件。
- `scripts/chassis_comm_udev.sh`
  udev 规则脚本，用于给底盘串口、雷达等设备创建固定别名。
- `urdf/` `meshes/`
  多种车型的机器人模型和网格文件。

## 主要节点

### 1. `chassis_comm_node`

节点类型：

```bash
rosrun chassis_comm_pkg chassis_comm_node
```

功能：

- 打开串口设备，默认 `/dev/chassis_serial`
- 订阅 `cmd_vel`
- 向底层单片机发送速度控制指令
- 从底层读取速度、IMU、电池电压数据
- 发布 `odom`、`chassis/imu`、`PowerVoltage`

默认参数：

- `usart_port_name`: `/dev/chassis_serial`
- `serial_baud_rate`: `115200`
- `odom_frame_id`: `odom`
- `robot_frame_id`: `base_footprint`
- `gyro_frame_id`: `gyro_link`
- `odom_x_scale`: `1.0`
- `odom_y_scale`: `1.0`
- `odom_z_scale_positive`: `1.0`
- `odom_z_scale_negative`: `1.0`

## 主要话题

### 订阅

- `/cmd_vel` (`geometry_msgs/Twist`)
  底盘速度控制输入

### 发布

- `/odom` (`nav_msgs/Odometry`)
  底盘里程计
- `/chassis/imu` (`sensor_msgs/Imu`)
  底盘上传的 IMU 数据
- `/PowerVoltage` (`std_msgs/Float32`)
  电池电压

## 最常用启动方式

### 1. 只启动底盘串口通信

```bash
roslaunch chassis_comm_pkg Car_base.launch
```

这个入口最适合：

- 只验证底盘串口是否正常
- 只需要 `cmd_vel -> 底盘` 和 `底盘 -> odom/imu`
- 不想连同导航、可视化一起拉起

### 2. 启动底盘基础运行框架

```bash
roslaunch chassis_comm_pkg chassis_comm.launch
```

这个入口除了底盘串口，还会按参数情况启动：

- 机器人模型可视化
- `robot_pose_ekf`
- 导航局部规划器
- 纯视觉导航相关组件

适合已经进入整车调试阶段时使用。

## 编译

在工作空间根目录执行：

```bash
cd ~/Car_AMR/navigation_system_ws
catkin_make
source devel/setup.bash
```

如果只想编译这个包：

```bash
catkin_make -DCATKIN_WHITELIST_PACKAGES="chassis_comm_pkg"
```

## 串口设备

默认串口是：

```bash
/dev/chassis_serial
```

建议先确认设备存在：

```bash
ls -l /dev/chassis_serial
readlink -f /dev/chassis_serial
```

如果没有这个别名，可以使用包里的 udev 脚本配置规则：

```bash
sudo bash scripts/chassis_comm_udev.sh
```

执行完后重新插拔设备，再检查别名是否生效。

## 常用检查命令

查看节点：

```bash
rosnode list
```

查看话题：

```bash
rostopic list
```

检查里程计：

```bash
rostopic hz /odom
rostopic echo -n 1 /odom
```

检查 IMU：

```bash
rostopic hz /chassis/imu
rostopic echo -n 1 /chassis/imu
```

检查电压：

```bash
rostopic echo -n 1 /PowerVoltage
```

## 注意事项

### 1. 这个包里有大量模板化内容

`launch/`、`urdf/`、`meshes/`、参数文件里包含很多车型和功能分支，但不代表当前项目都会用到。实际调试时，优先关注：

- `Car_base.launch`
- `chassis_comm.launch`
- `launch/include/base_serial.launch`
- `src/chassis_comm.cpp`

### 2. 部分 launch 文件存在历史遗留

包里有一些导航、建图类 launch 文件仍带有旧模板痕迹，使用前建议先检查其 `include` 的文件名是否和当前仓库一致。

### 3. 串口异常通常先查设备层

如果启动后出现串口读取失败，优先检查：

- USB 线是否稳定
- 底盘控制板是否上电
- `/dev/chassis_serial` 是否指向正确设备
- 是否有其他程序占用串口

## 相关文件

- [CMakeLists.txt](./CMakeLists.txt)
- [package.xml](./package.xml)
- [launch/Car_base.launch](./launch/Car_base.launch)
- [launch/chassis_comm.launch](./launch/chassis_comm.launch)
- [launch/include/base_serial.launch](./launch/include/base_serial.launch)
- [src/chassis_comm.cpp](./src/chassis_comm.cpp)
