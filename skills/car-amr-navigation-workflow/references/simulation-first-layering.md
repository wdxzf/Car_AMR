# 仿真优先与目标分层

## 目录

1. 适用场景
2. 推荐推进顺序
3. 目标分层
4. 当前仓库里的落点
5. 常见收敛动作

## 适用场景

- 用户要从 `roslaunch navigation_exp_pkg simulation_movebase.launch` 开始梳理工程
- 用户明确说先不碰 `fast_lio_exp`、`livox_ros_driver2`、`chassis_comm_pkg`
- 用户想先把导航主链跑通，再逐步接入定位、驱动、实车
- 用户在问“现在应该先干什么”“架构怎么拆更合理”

## 推荐推进顺序

1. 先收敛纯仿真最小闭环：
   - `map_server`
   - `move_base`
   - `navigation_simulate.py`
   - `RViz`
2. 再清理 `navigation_movebase.launch` 与 `navigation_other.launch` 的重复职责：
   - 避免重复启动 `map_server`
   - 避免同时存在两条 `/local_map` 来源
   - 避免把任务层或实车层混进基础仿真
3. 再验证自定义局部规划器：
   - 只依赖基础 TF，例如 `body`
   - 不默认依赖 `body_2d`
   - 对空路径和 TF 异常安全返回
4. 最后才逐步加回：
   - `map_trans_toolkit_pkg` 的高程图/点云链路
   - `fast_lio`
   - `livox_ros_driver2`
   - `chassis_comm_pkg`

## 目标分层

### 1. simulation

- 目的：提供最小可运行导航闭环
- 典型文件：
  - `navigation_exp_pkg/launch/simulation_movebase.launch`
  - `navigation_exp_pkg/scripts/navigation_simulate.py`

### 2. navigation-core

- 目的：提供全局规划、局部规划、`move_base` 配置与导航接口
- 典型文件：
  - `navigation_exp_pkg/launch/navigation_movebase.launch`
  - `navigation_exp_pkg/launch/navigation_graph.launch`
  - `my_planner`
  - `navigation_exp_pkg/src/*.cpp`

### 3. map-tools

- 目的：处理点云、PGM、graph、高程图、局部地图转换
- 典型包：
  - `map_trans_toolkit_pkg`

### 4. localization

- 目的：建图、重定位、`map -> camera_init -> body` 链路
- 典型包：
  - `fast_lio_exp`（真实包名 `fast_lio`）

### 5. hardware

- 目的：底盘控制、传感器驱动、实车话题与 TF 对接
- 典型包：
  - `chassis_comm_pkg`
  - `livox_ros_driver2`

### 6. bringup

- 目的：按场景组合系统，而不是在核心功能包中硬耦合
- 推荐拆成：
  - 仿真 bringup
  - 定位 bringup
  - 实车 bringup

## 当前仓库里的落点

- `simulation_movebase.launch` 应作为仿真入口
- `navigation_movebase.launch` 应只负责 `move_base` 主链与参数
- `navigation_other.launch` 应逐步收敛成可复用组件集合，而不是默认把所有链路都开起来
- `Car_nav.launch` 更适合作为后续实车 bringup 雏形，不适合作为当前架构收敛入口

## 常见收敛动作

- 关闭 `launch_map_trans`，如果仿真节点已经直接发布 `/local_map`
- 关闭 `agv_nav_task`，如果当前任务不是验证航点队列
- 把实车相关 include 从仿真路径剥离
- 把 `base_local_planner` 的 frame 依赖从 `body_2d` 收回到 `body`
- 修掉 costmap 参数的旧写法与重复注入，先让基础导航无 warning
