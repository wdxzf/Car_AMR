# 地图转换工具
这是一个用于进行地图处理的包，包含了地图转化、切割、发布等功能。


## 依赖包
假设你已经安装好了 ros1 环境，那么需要额外安装的包还有：
```shell
sudo apt install ros-<ROS_DISTRO>-pcl-ros

sudo apt install ros-<ROS_DISTRO>-grid-map
sudo apt install ros-<ROS_DISTRO>-grid-map-core
sudo apt install ros-<ROS_DISTRO>-grid-map-cv
sudo apt install ros-<ROS_DISTRO>-grid-map-ros

sudo apt install libpcl-dev
sudo apt install libyaml-cpp-dev
sudo apt install libopencv-dev

pip install open3d
pip install opencv-python
```

##  编译
进入工作空间后直接编译：
```shell
source /opt/ros/<ROS_DISTRO>/setup.bash
catkin_make
```

## 组件
本项目包括众多组件，各自的名称和功能如下：
### PCD 处理 scripts_pcdproc
| 名称              | 功能                                                                                              |
| ----------------- | ------------------------------------------------------------------------------------------------- |
| merge_pcd.py      | 根据先验进行点云配准和拼接                                                                        |
| pcd_split.py      | 根据给定参数把点云切割成多个小块并生成参数文件，用于处理大型点云                                  |
| pcd_loader.launch | 根据机器人位置动态加载附近的点云切片以保证在大型场景仅消耗较小的内存，点云切片由 pcd_spliter 生成 |
| pcd_reader.launch | 读取 pcd 文件，可以在 vscode 的 pcd-viewer 加载不动的情况下直接用 rviz 来查看                     |


### PCD 转化 scripts_pcdtrns
| 名称                     | 功能                                                                                    |
| ------------------------ | --------------------------------------------------------------------------------------- |
| pcd_to_pgm.launch        | 将点云转化为 pgm 格式并保存，来自 github 开源项目 pcd2pgm                               |
| pcd_to_pgm_by_elv.launch | 先把点云转化为高程图，然后由高程差得到 pgm 地图，用于应对含有斜坡的地形                 |
| pcd_to_graph.py          | 由点云检测出可站立区域点云（下面是平地，上方为空的区块），然后由此生成3维空间中的无向图 |
| pointCloud2Laserscan.cpp | 重构实现截取高度跟随 body 的 z 坐标移动的转化节点                                       |

### 高程图相关 scripts_elv
| 名称                           | 功能                                           |
| ------------------------------ | ---------------------------------------------- |
| pc_accumulate.cpp              | 积累多帧的点云，给高程图转化提供比较密集的点云 |
| pc_to_elevation.launch         | 将点云转化为高程图                             |
| elevation_clip.launch          | 高程图剪裁和降采样                             |
| elevation_to_map.launch.launch | 高程图转平面图并发布                           |

### 无向图相关 scripts_graph
| 名称                           | 功能                                                                                    |
| ------------------------------ | --------------------------------------------------------------------------------------- |
| * pcd_to_graph.py              | 由点云检测出可站立区域点云（下面是平地，上方为空的区块），然后由此生成3维空间中的无向图 |
| get_graph_from_image.py        | 由 pgm 平面地图生成无向图                                                               |
| record_trajectory.py           | 录制轨迹，用于生成无向图                                                                |
| trajectory_proccessor.py       | 处理录制的轨迹，降噪平滑                                                                |
| * get_graph_from_trajectory.py | 由录制的轨迹生成无向图                                                                  |
| discret_image.py               | 地图离散化工具                                                                          |
| view_graph_3d.py               | 显示无向图                                                                              |

