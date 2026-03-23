---
name: car-amr-navigation-workflow
description: 面向 /home/w/Car_AMR/navigation_system_ws 的 ROS1 导航项目工作流技能。用于在本仓库中处理或排查先验地图转换、PGM 与 graph 生成、仿真导航、launch 组合、参数修改、导航链路核对，以及按“先纯仿真、后定位/驱动、最后实车”的顺序推进整体架构分层；当请求涉及 navigation_system_ws、map_trans_toolkit_pkg、navigation_exp_pkg、仿真启动、simulation_movebase、地图预处理、导航架构梳理、模块分层或逐步接入 FAST-LIO / Livox / chassis_comm_pkg 时使用。
---

# Car AMR 导航工作流

## 概述

围绕本仓库的地图处理、图导航、move_base 导航与分阶段架构收敛执行任务。先判断当前任务是否应停留在“纯仿真层”，再决定是否继续读取定位、驱动或实车资料，避免一开始把整条链路混在一起。

## 默认工作流

1. 先运行 `python3 scripts/inspect_navigation_workspace.py`，快速查看包、README、launch 与脚本分布。
2. 按任务类型选择参考资料：
   - 纯仿真、launch 收敛、目标分层：读取 `references/simulation-first-layering.md`
   - 地图生成、点云处理、PGM/graph 转换：读取 `references/map-and-nav-pipeline.md`
   - 启动入口、include 链、仓库已知风险：读取 `references/entrypoints-and-risks.md`
   - 任务已经进入底盘通讯、TF 对齐、实车联调：切换到 `$car-amr-real-vehicle-integration`
3. 如果用户正在梳理架构或刚开始接手工作区，默认采用“仿真优先”：
   - 先只保留 `simulation_movebase.launch -> navigation_movebase.launch -> navigation_other.launch`
   - 先隔离 `fast_lio_exp`、`livox_ros_driver2`、`chassis_comm_pkg`
   - 先验证 `map_server + move_base + navigation_simulate.py + RViz` 的最小闭环
4. 修改前先确认真实入口文件，不要只看 README 就改代码；优先沿 `simulation_*.launch`、`navigation_*.launch`、`Car_nav.launch` 的 include 链向下追。
5. 处理导航问题时先分清两条模式：
   - `move_base` 模式：核心入口是 `navigation_movebase.launch`
   - 图导航模式：核心入口是 `navigation_graph.launch`
6. 在纯仿真阶段，优先删除或关闭重复链路：
   - 关闭 `launch_map_trans`，如果 `/local_map` 已由仿真节点直接发布
   - 关闭 `agv_nav_task`，如果当前目标只是验证基础导航闭环
   - 避免让局部规划器硬依赖 `body_2d` 这类只在特定链路下出现的 frame
7. 处理 FAST-LIO/重定位时，先核对 `fast_lio` 包名、配置文件与 `mapping_mid360.launch` / `localization.launch` 的参数，再动代码。
8. 需要修改话题名、frame 或 launch 参数时，始终从源码和 launch 中核实，不要靠经验猜默认值。

## 仓库关键事实

- 工作区根目录是 `navigation_system_ws`，关键包主要是 `map_trans_toolkit_pkg`、`navigation_exp_pkg`、`fast_lio_exp`（包名实际为 `fast_lio`）、`chassis_comm_pkg`、`livox_ros_driver2`。
- 项目存在三类核心地图产物：`map.pcd`、`map.yaml`/`map.pgm`、`*_graph.yaml`。
- 图导航依赖 `/node_graph` 与 `/local_map`；`move_base` 模式依赖 `/map` 与 `/scan`/局部代价地图链路。
- `navigation_exp_pkg` 主要承担导航编排，`map_trans_toolkit_pkg` 负责地图转换，`fast_lio` 负责 SLAM/重定位，`chassis_comm_pkg` 更接近底盘和机器人模型。
- 当前最适合收敛架构的入口是 `simulation_movebase.launch`，不是 `Car_nav.launch`。
- `body` 是更基础的机器人坐标系；`body_2d` 只在特定地图转换链路里派生，不能默认假设始终存在。

## 执行约束

- 做整体架构优化时，优先按分层拆解：
  - `simulation`：纯仿真与最小导航闭环
  - `navigation-core`：move_base / graph 导航 / 局部规划
  - `map-tools`：地图转换与预处理
  - `localization`：FAST-LIO 与重定位
  - `hardware`：底盘通信与传感器驱动
  - `bringup`：按场景组合 launch，而不是在核心包里硬 include
- 改参数前先找对应 `params/` 文件和 launch 注入位置。
- 如果任务跨多个包，优先新增包装 launch、适配脚本或桥接节点，少直接改第三方/供应商包。
- 解释方案时直接引用实际仓库路径、话题名与 frame 名，不要泛化成教科书式表述。
- 在回复里引用文件时，使用 Markdown 绝对路径链接，如 `[my_planner.cpp](/home/w/Car_AMR/navigation_system_ws/src/my_planner/src/my_planner.cpp#L90)`；不要使用 `file://` URI。
- 如果只是处理实车对接，不要在这个技能里重复展开底盘通讯细节，直接切到 `$car-amr-real-vehicle-integration`。

## 资源

- `scripts/inspect_navigation_workspace.py`：快速列出工作区包、launch 与脚本概况。
- `references/simulation-first-layering.md`：纯仿真优先的推进顺序与目标分层建议。
- `references/map-and-nav-pipeline.md`：地图处理与导航链路总览。
- `references/entrypoints-and-risks.md`：真实入口文件、include 关系和已知坑位。
