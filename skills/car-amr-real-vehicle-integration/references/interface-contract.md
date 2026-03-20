# 接口契约与对齐要点

## 目录

1. 控制链路
2. 定位链路
3. 局部地图链路
4. TF 对齐重点
5. 实车接入检查表

## 控制链路

### 当前仓库内可见的控制出口

- `navigation_exp_pkg/src/local_planner.cpp`
  - 默认发布：`/cmd_vel`
- `navigation_exp_pkg/scripts/cmd_controller.py`
  - 默认手动控制话题：`/cmd_vel`

### 当前仓库内可见的控制入口

- `turn_on_wheeltec_robot/launch/include/base_serial.launch`
  - 启动节点：`wheeltec_robot_node`
  - 串口设备：`/dev/chassis_serial`
  - 波特率：`115200`
  - 默认消费：`cmd_vel`
  - 当 `smoother=true` 时改为消费 `smoother_cmd_vel`

## 定位链路

### Livox 与 FAST-LIO

- `fast_lio/launch/mapping_mid360.launch`
  - 默认配置：`config/mid360_down.yaml`
  - 默认点云输入：`/livox/lidar`
  - 默认 IMU 输入：`/livox/imu2`
- `fast_lio/scripts/imu_fixer.py`
  - 订阅：`/livox/imu`
  - 发布：`/livox/imu2`

### 重定位与融合

- `fast_lio/scripts/transform_fusion.py`
  - 订阅：`/Odometry`
  - 订阅：`/map_to_odom`
  - 发布：`/localization`
  - 广播 TF：`map -> camera_init`
  - 发布里程计 child：`body`

### 导航读取的机器人 frame

- `navigation_exp_pkg/launch/navigation_graph.launch`
  - 默认 `gp_robot_frame_id = body`
  - 默认 `lp_robot_frame_id = body`
- `navigation_exp_pkg/src/local_planner.cpp`
  - 如果 launch 不覆盖，默认 `lp_robot_frame_id = base_link`

## 局部地图链路

- `navigation_exp_pkg/launch/navigation_other.launch`
  - 点云累积输入：`/cur_scan_in_map`
  - 局部高程图输出：`/elevation_map`
  - 局部栅格输出：`/local_map`
  - 激光输出：`/scan`
- 图导航模式还需要：
  - `/node_graph`
  - `/move_base_simple/goal`
  - `/global_plan`

## TF 对齐重点

### 当前仓库里至少存在这几组 frame 习惯

- FAST-LIO 链：`map -> camera_init -> body`
- 底盘链：`odom` 或 `odom_combined` -> `base_footprint`
- 机器人模型链：`base_footprint -> base_link`

### 实车接入时必须回答的问题

1. 导航究竟以 `body` 还是 `base_link` 作为机器人主体？
2. 底盘输出的里程计是 `odom -> base_footprint`，还是其他形式？
3. `body` 到 `base_link` 是静态关系还是动态关系？
4. FAST-LIO 输出的 `body` 与底盘的 `base_footprint` 是否指向同一物理原点？

### 推荐做法

- 选一个主导航机体 frame，通常是 `body` 或 `base_link`
- 其余 frame 统一通过明确的 TF 补齐
- 不要同时让多个节点各自发布相互冲突的主 TF

## 实车接入检查表

- 底盘节点能稳定消费 `/cmd_vel`
- 实车里程计与 TF 持续更新
- Livox 点云、IMU 时间戳正常
- `fast_lio` 位姿稳定，且先验地图对齐正确
- `/local_map` 或 `/scan` 已建立
- `/move_base_simple/goal` 下发后，规划与控制链路都能闭环
