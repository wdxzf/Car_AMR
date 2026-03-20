---
name: car-amr-navigation-workflow
description: 面向 /home/w/Car_AMR/navigation_system_ws 的 ROS1 导航项目工作流技能。用于在本仓库中处理或排查先验地图转换、PGM 与 graph 生成、仿真导航、FAST-LIO 建图与重定位、Livox Mid-360 接入、launch 组合、参数修改与链路核对；当请求涉及 navigation_system_ws、map_trans_toolkit_pkg、navigation_exp_pkg、fast_lio_exp、仿真启动、地图预处理或导航链路排查时使用。
---

# Car AMR 导航工作流

## 概述

围绕本仓库的地图处理、SLAM/定位、图导航与 move_base 导航执行任务。先定位任务属于哪条链路，再只加载对应参考文件，避免一次性读取整个工作区。

## 默认工作流

1. 先运行 `python3 scripts/inspect_navigation_workspace.py`，快速查看包、README、launch 与脚本分布。
2. 按任务类型选择参考资料：
   - 地图生成、点云处理、PGM/graph 转换：读取 `references/map-and-nav-pipeline.md`
   - 启动入口、include 链、仓库已知风险：读取 `references/entrypoints-and-risks.md`
   - 任务已经进入底盘通讯、TF 对齐、实车联调：切换到 `$car-amr-real-vehicle-integration`
3. 修改前先确认真实入口文件，不要只看 README 就改代码；优先沿 `simulation_*.launch`、`navigation_*.launch`、`Car_nav.launch` 的 include 链向下追。
4. 处理导航问题时先分清两条模式：
   - `move_base` 模式：核心入口是 `navigation_movebase.launch`
   - 图导航模式：核心入口是 `navigation_graph.launch`
5. 处理 FAST-LIO/重定位时，先核对 `fast_lio` 包名、配置文件与 `mapping_mid360.launch` / `localization.launch` 的参数，再动代码。
6. 需要修改话题名、frame 或 launch 参数时，始终从源码和 launch 中核实，不要靠经验猜默认值。

## 仓库关键事实

- 工作区根目录是 `navigation_system_ws`，关键包主要是 `map_trans_toolkit_pkg`、`navigation_exp_pkg`、`fast_lio_exp`（包名实际为 `fast_lio`）、`turn_on_wheeltec_robot`、`livox_ros_driver2`。
- 项目存在三类核心地图产物：`map.pcd`、`map.yaml`/`map.pgm`、`*_graph.yaml`。
- 图导航依赖 `/node_graph` 与 `/local_map`；`move_base` 模式依赖 `/map` 与 `/scan`/局部代价地图链路。
- `navigation_exp_pkg` 主要承担导航编排，`map_trans_toolkit_pkg` 负责地图转换，`fast_lio` 负责 SLAM/重定位，`turn_on_wheeltec_robot` 更接近底盘和机器人模型。

## 执行约束

- 改参数前先找对应 `params/` 文件和 launch 注入位置。
- 如果任务跨多个包，优先新增包装 launch、适配脚本或桥接节点，少直接改第三方/供应商包。
- 解释方案时直接引用实际仓库路径、话题名与 frame 名，不要泛化成教科书式表述。
- 如果只是处理实车对接，不要在这个技能里重复展开底盘通讯细节，直接切到 `$car-amr-real-vehicle-integration`。

## 资源

- `scripts/inspect_navigation_workspace.py`：快速列出工作区包、launch 与脚本概况。
- `references/map-and-nav-pipeline.md`：地图处理与导航链路总览。
- `references/entrypoints-and-risks.md`：真实入口文件、include 关系和已知坑位。
