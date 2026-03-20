# 入口文件与已知风险

## 目录

1. 关键入口
2. include 关系
3. 已知坑位

## 关键入口

- `navigation_system_ws/README.md`：项目级说明，适合先建立全局认识。
- `navigation_exp_pkg/launch/navigation_movebase.launch`：move_base 模式主入口。
- `navigation_exp_pkg/launch/navigation_graph.launch`：图导航模式主入口。
- `navigation_exp_pkg/launch/navigation_other.launch`：共享的定位、地图发布、局部地图转化与 RViz 入口。
- `navigation_exp_pkg/launch/simulation_movebase.launch`：move_base 仿真入口。
- `navigation_exp_pkg/launch/Car_nav.launch`：带底盘 bringup 的实车导航入口雏形。
- `fast_lio/launch/mapping_mid360.launch`：Livox Mid-360 建图入口。
- `fast_lio/launch/localization.launch`：先验地图重定位入口。
- `map_trans_toolkit_pkg/launch/node_graph_loader.launch`：graph 发布入口。

## include 关系

### move_base

`simulation_movebase.launch` -> `navigation_movebase.launch` -> `navigation_other.launch`

### 图导航

`navigation_graph.launch` -> `navigation_other.launch`

### 实车入口雏形

`Car_nav.launch` -> `navigation_other.launch` + `turn_on_wheeltec_robot/launch/Car_base.launch`

## 已知坑位

### 1. 目录名与包名不同

- 目录是 `fast_lio_exp`
- `package.xml` 里的真实包名是 `fast_lio`
- 修改 launch 或 `$(find ...)` 时按包名处理，不要按目录名猜

### 2. `navigation_other.launch` 引用了不存在的脚本

- launch 中使用的是 `publish_initial_pose2.py`
- 当前仓库实际存在的是 `fast_lio_exp/scripts/publish_initial_pose.py`
- 如果相关 launch 启动失败，优先检查这里

### 3. `navigation_exp_pkg/package.xml` 存在依赖拼写风险

- 文件里写的是 `gird_map_ros`
- 常见依赖名实际通常是 `grid_map_ros`
- 如果新环境下 `catkin_make` 卡在依赖解析，优先检查这里

### 4. `simulation_movebase.launch` 依赖 `agv_nav_task`

- 当前工作区里存在 `agv_nav_task`
- 如果换到干净分支或其他机器，先确认这个包是否仍在工作区中

### 5. `move_base` 默认加载了自定义局部规划器

- `navigation_movebase.launch` 里设置了 `base_local_planner = my_planner/MyPlanner`
- 如果你只想验证基础导航链路，需要确认 `my_planner` 已成功编译并导出插件

### 6. 子集编译时要先确认包组合

- 顶层 README 提到过可暂时隐藏 `fast_lio_exp` 和 `livox_ros_driver2` 目录来避免影响其他包编译
- 在只做地图工具或纯导航调试时，先明确是否需要完整工作区编译
