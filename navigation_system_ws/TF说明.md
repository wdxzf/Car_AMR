# TF说明

## 1. 目的

本文档整理 `navigation_system_ws` 中 TF 坐标系关系，重点说明：

- 纯仿真模式下这些坐标系怎么来的
- 实车 + FAST-LIO 模式下这些坐标系怎么来的
- 全局规划、局部规划、局部地图分别应该使用哪个坐标系

当前仓库里最常讨论的几个 frame 是：

- `map`
- `camera_init`
- `body`
- `body_2d`

---

## 2. 核心含义

### `map`

- 全局地图坐标系
- 和先验地图绑定
- 适合全局规划、全局目标点、全局定位结果

### `camera_init`

- FAST-LIO 这次运行建立的局部 SLAM 参考系
- 含义更接近常规 ROS 导航中的 `odom`
- 适合局部规划、连续位姿估计

### `body`

- 机器人本体坐标系
- 含义更接近常规 ROS 导航中的 `base_link`
- 表示机器人当前姿态

### `body_2d`

- 从 `body` 派生出来的二维导航坐标系
- 主要给高程图/二维局部地图链路使用
- 去掉 3D 姿态中的非平面影响，只保留平面导航需要的姿态信息

---

## 3. 推荐理解方式

可以先把这套 TF 近似映射成常规导航语义：

```text
map         ~= 全局地图系
camera_init ~= odom
body        ~= base_link
body_2d     ~= 平面化后的 base_link
```

注意：这是“语义近似”，不是完全同名替换。

---

## 4. 纯仿真模式下的 TF

当前纯仿真入口通常是：

- `navigation_exp_pkg/launch/simulation_movebase.launch`

这条链路里：

1. `map -> camera_init`
   - 由 `simulation_movebase.launch` 中的静态 TF 发布
   - 当前通常设为恒等变换

2. `map -> body`
   - 由 `navigation_exp_pkg/scripts/navigation_simulate.py` 发布
   - 随 `/cmd_vel` 更新

因此纯仿真里可以近似认为：

```text
map ≈ camera_init
```

也就是说：

- 即使 `camera_init` 固定不动，车仍然可以动
- 因为真正变化的是 `map -> body`

### 纯仿真关系图

```text
map ----(静态)----> camera_init
 |
 +----(仿真节点实时发布)----> body
```

### 纯仿真阶段的建议

- 全局规划：用 `map`
- 局部规划：当前用 `camera_init` 或 `map` 都能工作，但建议尽量保持和实车一致，保留 `camera_init`
- 自定义局部规划器：优先依赖 `body`，不要强依赖 `body_2d`

---

## 5. 实车 + FAST-LIO 模式下的 TF

实车模式下，`camera_init` 不是手工固定出来的，而是 FAST-LIO 运行时建立的局部参考系。

### 来源

1. FAST-LIO 发布 `camera_init -> body`
   - 表示当前机器人相对本次运行局部 SLAM 参考系的位姿

2. 重定位链路发布 `map -> camera_init`
   - 表示局部 SLAM 参考系相对全局地图的对齐关系
   - 常见来源是 `global_localization` + `transform_fusion.py`

因此实车模式里最典型的 TF 是：

```text
map -> camera_init -> body
```

### 实车关系图

```text
map ----(重定位/融合)----> camera_init ----(FAST-LIO)----> body
```

### 运行语义

- `camera_init`
  - 表示本次运行的局部里程计世界
  - 机器人启动瞬间通常和 `body` 重合或接近重合
  - 机器人移动后，不再和 `body` 重合

- `map`
  - 表示全局地图世界
  - 语义上应稳定
  - 真正会变化的通常不是 `map` 本身，而是 `map -> camera_init`

---

## 6. `body` 和 `body_2d` 的区别

### `body`

- 真实机器人本体姿态
- 可带有 `z / roll / pitch / yaw`
- 适合机器人本体控制和一般 TF 查询

### `body_2d`

- 从 `body` 派生
- 通常保留 `x / y / yaw`
- 去掉对平面导航不重要的高度和倾斜影响
- 主要给局部地图、高程图、二维规划链路使用

当前仓库里，`body_2d` 主要由：

- `map_trans_toolkit_pkg/src/pc_to_elevation.cpp`

中的定时 TF 发布逻辑产生。

如果没有启动高程图/地图转换链路，就不能默认 `body_2d` 一定存在。

---

## 7. 全局规划和局部规划应该用哪个

### 全局代价地图

- `global_costmap.global_frame = map`
- 原因：全局规划应该面向先验地图和全局目标

### 局部代价地图

- `local_costmap.global_frame = camera_init`
- 原因：局部规划更需要连续、短时稳定的参考系
- 如果重定位更新了 `map -> camera_init`，局部规划直接挂在 `map` 下更容易跳变

### 机器人本体

- `robot_base_frame = body`

---

## 8. 当前工程建议

### 纯仿真阶段

建议优先采用最小闭环：

- `map_server`
- `move_base`
- `navigation_simulate.py`
- `RViz`

并保持：

- `global_costmap` 看 `map`
- `local_costmap` 看 `camera_init`
- 局部规划器内部优先使用 `body`

### 后续接入 FAST-LIO 时

继续保留：

```text
map -> camera_init -> body
```

这样可以平滑从纯仿真过渡到实车，不必重新推翻导航层语义。

---

## 9. 一句话总结

```text
map         = 全局地图世界
camera_init = 本次运行的局部 SLAM 世界
body        = 机器人本体
body_2d     = 给二维导航用的平面化 body
```

最常见、也最值得记住的主链是：

```text
map -> camera_init -> body
```
