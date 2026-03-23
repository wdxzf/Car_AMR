---
name: car-amr-real-vehicle-integration
description: 面向 /home/w/Car_AMR/navigation_system_ws 的实车接入与联调技能。用于接入真实底盘、补齐 `/cmd_vel` 到串口或 CAN 的控制链路、核对传感器话题与 TF、设计 bringup launch、排查 Livox Mid-360 加 FAST-LIO 加导航栈的实车问题，以及编写联调清单、接口适配节点或上线步骤；当请求涉及底盘通讯、实车导航、传感器对齐、里程计融合、TF 设计或分阶段 bringup 时使用。
---

# Car AMR 实车接入

## 概述

把本仓库现有的仿真/离线导航能力整理成可落地的实车接入流程。重点处理底盘通讯、传感器话题映射、TF 统一、分阶段 bringup 与联调检查表。
代码采用简洁的中文注释
## 默认工作流

1. 先运行 `python3 scripts/collect_realcar_interfaces.py`，收集关键 launch、脚本和源码里已经出现的话题与 frame。
2. 读取 `references/realcar-architecture.md`，先定系统边界，再决定本次任务是补 launch、补桥接节点，还是改参数。
3. 只要任务涉及 `/cmd_vel`、里程计、定位输出、TF 或雷达输入，继续读取 `references/interface-contract.md`。
4. 落方案时优先采用“包装层”：
   - 新增项目自己的 bringup launch
   - 新增适配节点或 remap
   - 少直接改 `livox_ros_driver2` 这类供应商/第三方包
5. 规划联调顺序时坚持分阶段 bringup：
   - 底盘通讯单独通
   - 雷达与 IMU 单独通
   - FAST-LIO 建图/定位单独通
   - 局部地图链路单独通
   - 导航闭环最后接入
6. 输出结果时给出明确的接口契约、launch 入口、测试步骤和风险点，不要只给抽象建议。

## 强制检查项

- 先明确谁生产、谁消费这些接口：`/cmd_vel`、`/Odometry`、`/map_to_odom`、`/localization`、`/livox/lidar`、`/livox/imu2`、`/node_graph`、`/local_map`、`/scan`。
- 先画清 TF 链再改代码，尤其区分 `map`、`camera_init`、`body`、`base_footprint`、`base_link`、`odom`、`odom_combined`。
- `turn_on_wheeltec_robot` 偏向 `base_footprint`/`base_link`，`fast_lio` 和 `navigation_exp_pkg` 更常使用 `body`；如果实车接入时这几个基座坐标不统一，优先补一层转换关系。
- Mid-360 默认链路下，`fast_lio/launch/mapping_mid360.launch` 使用 `config/mid360_down.yaml`，其输入是 `/livox/lidar` 与 `/livox/imu2`。
- 任何“改一处就能通”的说法都不可信；实车问题通常至少同时涉及话题、TF 和时序三个面。
- 在回复里引用文件时，使用 Markdown 绝对路径链接，如 `[mapping_mid360.launch](/home/w/Car_AMR/navigation_system_ws/src/fast_lio/launch/mapping_mid360.launch)`；不要使用 `file://` URI。

## 资源

- `scripts/collect_realcar_interfaces.py`：从关键文件中提取话题和 frame 线索。
- `references/realcar-architecture.md`：实车接入的分层与分阶段 bringup 策略。
- `references/interface-contract.md`：本仓库当前可观察到的接口契约与对齐要点。

