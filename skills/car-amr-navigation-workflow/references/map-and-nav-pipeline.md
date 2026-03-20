# 地图与导航链路

## 目录

1. 工作区主包
2. 离线地图处理链路
3. 运行时导航链路
4. 常见任务落点

## 工作区主包

- `map_trans_toolkit_pkg`：点云切片、PCD 转 PGM、高程图、graph 生成、节点图发布。
- `navigation_exp_pkg`：图导航、move_base 导航、仿真入口、导航 launch 编排。
- `fast_lio`：Livox Mid-360 建图、重定位、`map -> camera_init -> body` 相关定位链路。
- `turn_on_wheeltec_robot`：底盘串口节点、机器人模型、基础 TF、通用导航配套 launch。
- `livox_ros_driver2`：Livox 雷达驱动。

## 离线地图处理链路

### 1. 先验点云来源

- 来源一：CAD/模型转点云，典型入口是 `map_trans_toolkit_pkg/maps/cad/stl2pcd.py`
- 来源二：实车扫描后由 FAST-LIO 保存的 PCD

### 2. 点云转平面图

- 入口 launch：`map_trans_toolkit_pkg/launch/pcd_to_pgm.launch`
- 适用场景：二维导航、环境基本可投影到平面
- 产物：`map.pgm` 与 `map.yaml`

### 3. 点云转 graph

- 三维点云直接转 graph：`map_trans_toolkit_pkg/scripts_pcdtrns/pcd_to_graph.py`
- 平面图离散成 graph：`map_trans_toolkit_pkg/scripts_graph/get_graph_from_image.py`
- 产物：`*_graph.yaml`

### 4. 高程图链路

- 点云累积：`pc_accumulate_node`
- 点云转高程：`pc_to_elevation_node`
- 高程转局部栅格：`elevation_to_map_node`
- 局部栅格转激光：`ocpg_to_laserscan`
- 适用场景：需要从 3D 传感器生成给局部规划器使用的 `local_map` 或 `/scan`

## 运行时导航链路

### move_base 模式

1. `navigation_movebase.launch` 启动 `move_base`
2. `navigation_other.launch` 提供 FAST-LIO、地图发布、局部地图链路和 RViz
3. 全局地图来自 `map_server`
4. 局部地图链路由 `pc_accumulate -> pc_to_elevation -> elevation_to_map -> ocpg_to_laserscan` 组成
5. 输出速度话题是 `/cmd_vel`

### 图导航模式

1. `navigation_graph.launch` 启动全局图规划节点与局部规划节点
2. `/node_graph` 由 `node_graph_loader.py` 发布
3. `/move_base_simple/goal` 作为目标输入
4. 全局规划输出 `/global_plan`
5. 局部规划读取 `/local_map`，输出 `/cmd_vel`

### 仿真模式

- `simulation_movebase.launch`：平面地图 + move_base 仿真
- `simulation_graph.launch`：graph 模式仿真
- `simulation_pkg` 与 `navigation_simulate.py` / `navigation_simulate3d.py` 用于虚拟 `body` 位姿与局部地图

## 常见任务落点

- “帮我从点云生成导航地图”：先看 `map_trans_toolkit_pkg` 和本文件的离线链路部分
- “帮我启动仿真导航”：先看 `navigation_exp_pkg/launch/simulation_*.launch`
- “帮我改图导航逻辑”：先看 `navigation_exp_pkg/src/global_planner.cpp` 和 `src/local_planner.cpp`
- “帮我调 FAST-LIO 重定位”：先看 `fast_lio/launch/localization.launch` 与 `scripts/transform_fusion.py`
