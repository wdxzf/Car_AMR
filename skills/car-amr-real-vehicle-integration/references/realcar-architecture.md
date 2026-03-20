# 实车接入架构

## 目录

1. 分层理解
2. 推荐 bringup 顺序
3. 适配策略
4. 交付物建议

## 分层理解

### 1. 设备层

- 底盘控制板或驱动器
- Livox Mid-360
- IMU、编码器、相机等附加传感器

### 2. 驱动层

- `turn_on_wheeltec_robot`：底盘串口节点、机器人基础模型、里程计与 TF
- `livox_ros_driver2`：雷达点云与 IMU 驱动

### 3. 定位层

- `fast_lio`：建图、重定位、`map -> camera_init -> body` 链路
- 如果底盘已经输出里程计，也要明确它是给 FAST-LIO 用、给导航用，还是两者都用

### 4. 地图与局部感知层

- `map_trans_toolkit_pkg`：先验地图发布、局部点云累积、高程图、局部栅格、激光扫描转换

### 5. 导航层

- `navigation_exp_pkg`：图导航、move_base、本地规划
- 决策层或任务层最终只需要把目标点送到 `/move_base_simple/goal` 或 action 接口

## 推荐 bringup 顺序

### 阶段 1：底盘独立联调

- 确认 `/cmd_vel` 能被真实底盘消费
- 确认串口或 CAN 设备名、波特率、权限稳定
- 确认底盘是否发布 `/odom` 或等价里程计

### 阶段 2：传感器独立联调

- 只起 Livox 驱动，确认 `/livox/lidar`、`/livox/imu` 是否稳定
- 如果使用倒装配置，确认 `imu_fixer.py` 后的 `/livox/imu2`

### 阶段 3：SLAM/定位联调

- 单独起 `fast_lio/launch/mapping_mid360.launch` 或 `fast_lio/launch/localization.launch`
- 先验证位姿输出是否稳定，再把它喂给导航链路

### 阶段 4：导航链路联调

- 验证 `/local_map`、`/scan`、`/node_graph`、`/map`
- 最后再验证 `/cmd_vel` 闭环

### 阶段 5：任务层接入

- 决策层只负责生成目标、暂停、取消与重试逻辑
- 不要在任务层掺入底盘或 TF 修复逻辑

## 适配策略

- 优先新增包装 launch，把第三方包参数显式化
- 优先新增桥接节点，把“仓库期望接口”和“实车真实接口”隔离
- 优先把 frame 冲突收敛到一处处理，不要在多个包里各自修一半

## 交付物建议

当用户要求“把实车接起来”时，优先交付这些内容：

- 一个新的实车 bringup launch
- 一份接口对照表
- 一个串口或 CAN 适配节点
- 一份分阶段联调 checklist
- 一份已知风险与回退方案
