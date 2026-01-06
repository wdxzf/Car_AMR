##这个是手柄控制文件（小鸡手柄）

# sensor_msgs/Joy 消息结构说明
header:
  seq: <int>                  # 消息序号（自动递增）
  stamp:                      # 时间戳（采集时刻）
    secs: <int>               # 秒
    nsecs: <int>              # 纳秒
  frame_id: "/dev/input/js0"  # 手柄设备名或数据源标识


axes:                         # 摇杆/扳机轴值列表（float数组）
  - <float>  # 轴0：左摇杆左右
  - <float>  # 轴1：左摇杆上下
  - <float>  # 轴2：RT左扳机
  - <float>  # 轴3：右摇杆上下
  - <float>  # 轴4：右摇杆左右
  - <float>  # 轴5：RT 右xuu机
  - <float>  # 轴6：十字键左右
  - <float>  # 轴7：十字键上下

buttons:                      # 按钮状态列表（int数组）
  - <int>  # 按钮0：A
  - <int>  # 按钮1：B
  - <int>  # 按钮2：X
  - <int>  # 按钮3：Y
  - <int>  # 按钮4：LB
  - <int>  # 按钮5：RB
  - <int>  # 按钮6：视图建
  - <int>  # 按钮7：菜单建
  - <int>  # 按钮8：左摇杆按下
  - <int>  # 按钮9：右摇杆按下
