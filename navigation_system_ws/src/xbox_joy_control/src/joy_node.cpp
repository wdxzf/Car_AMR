/*
 * joy_node
 * Copyright (c) 2009, Willow Garage, Inc.
 * All rights reserved.
 *
 * BSD 许可声明略（保持原样）
 */

// \author: Blaise Gassend

#include <string>

#include <dirent.h>
#include <fcntl.h>
#include <linux/input.h>
#include <linux/joystick.h>
#include <math.h>
#include <sys/stat.h>
#include <unistd.h>

#include <diagnostic_updater/diagnostic_updater.h>
#include <ros/ros.h>
#include <sensor_msgs/Joy.h>
#include <sensor_msgs/JoyFeedbackArray.h>

/**
 * @brief Joystick 类：打开并读取 Linux 手柄设备（/dev/input/js*），
 * 将按钮/轴事件合并为 ROS 消息 `sensor_msgs/Joy` 发布到话题 `joy`，
 * 并可接收 `joy/set_feedback` 做震动反馈（FF_RUMBLE）。
 *
 * 主要功能点：
 * 1) 设备选择：可通过设备路径 `dev` 或设备名 `dev_name` 自动匹配。
 * 2) 死区与归一化：将原始 [-32767, 32767] 线性映射到 [-1, 1]，并支持 deadzone。
 * 3) 合并/限流：coalesce_interval 合并短时间内多事件，autorepeat_rate 自动重复发布。
 * 4) 诊断输出：通过 diagnostic_updater 周期发布驱动状态信息。
 * 5) 震动反馈：可从 `joy/set_feedback` 接收 rumble 并写入 event 设备。
 */

class Joystick
{
private:
  // ===== ROS 相关 =====
  ros::NodeHandle nh_;                 // 全局命名空间 NodeHandle
  ros::Publisher pub_;                 // 发布 /joy
  diagnostic_updater::Updater diagnostic_; // 诊断工具

  // ===== 运行状态与参数 =====
  bool open_ = false;                  // 设备是否已成功打开
  bool sticky_buttons_ = false;        // 粘滞按钮：按下翻转 0/1，再按才切回
  bool default_trig_val_ = false;      // 触发器默认值是否在中点（老行为兼容）
  std::string joy_dev_;                // 设备路径（默认 /dev/input/js0）
  std::string joy_dev_name_;           // 设备名匹配（优先用名字搜索得到路径）
  std::string joy_dev_ff_;             // force feedback 对应的 event 设备（用于震动）
  double deadzone_ = 0.05;             // 轴死区（0~1，靠近中心的值置 0）
  double autorepeat_rate_ = 1.0;       // 自动重复发布频率 Hz；0 表示不重复
  double coalesce_interval_ = 0.001;   // 合并事件的时间窗口（秒），默认 1ms（约 1000Hz）
  int event_count_ = 0;                // 最近统计周期内接收到的事件数量
  int pub_count_ = 0;                  // 最近统计周期内发布的次数
  double lastDiagTime_ = 0.0;          // 上次诊断时间戳（秒）

  // ===== Force Feedback（震动反馈）=====
  int ff_fd_ = -1;                     // 打开的 event 设备文件描述符
  struct ff_effect joy_effect_;        // 震动效果描述
  bool update_feedback_ = false;       // 是否需要上传新的 FF 效果

  /**
   * @brief 诊断回调：定期汇报节点状态（open、话题名、设备、参数与速率等）
   */
  void diagnostics(diagnostic_updater::DiagnosticStatusWrapper& stat)
  {
    double now = ros::Time::now().toSec();
    double interval = now - lastDiagTime_;

    if (open_) stat.summary(0, "OK");
    else       stat.summary(2, "Joystick not open.");

    stat.add("topic", pub_.getTopic());
    stat.add("device", joy_dev_);
    stat.add("device name", joy_dev_name_);
    stat.add("dead zone", deadzone_);
    stat.add("autorepeat rate (Hz)", autorepeat_rate_);
    stat.add("coalesce interval (s)", coalesce_interval_);
    stat.add("recent joystick event rate (Hz)", event_count_ / std::max(interval, 1e-9));
    stat.add("recent publication rate (Hz)", pub_count_ / std::max(interval, 1e-9));
    stat.add("subscribers", pub_.getNumSubscribers());
    stat.add("default trig val", default_trig_val_);
    stat.add("sticky buttons", sticky_buttons_);

    // 重置统计计数与时间戳
    event_count_ = 0;
    pub_count_ = 0;
    lastDiagTime_ = now;
  }

  /**
   * @brief 通过手柄“设备名”在 /dev/input 下搜寻第一个匹配的 js* 字符设备
   * @param joy_name 想要匹配的设备名（由 ioctl JSIOCGNAME 得到的字符串）
   * @return 找到则返回 /dev/input/jsX 完整路径，否则返回空串
   *
   * 注意：这能避免用户不知道 js 编号（热插拔会变）的问题，提升鲁棒性。
   */
  std::string get_dev_by_joy_name(const std::string& joy_name)
  {
    const char path[] = "/dev/input";  // 注意此处没有末尾斜杠
    struct dirent *entry;
    struct stat stat_buf;

    DIR *dev_dir = opendir(path);
    if (dev_dir == nullptr)
    {
      ROS_ERROR("Couldn't open %s. Error %i: %s.", path, errno, strerror(errno));
      return "";
    }

    while ((entry = readdir(dev_dir)) != nullptr)
    {
      // 只关心名字以 "js" 开头的条目（手柄类字符设备）
      if (strncmp(entry->d_name, "js", 2) != 0)
        continue;

      std::string current_path = std::string(path) + "/" + entry->d_name;
      if (stat(current_path.c_str(), &stat_buf) == -1)
        continue;

      // 必须是字符设备
      if (!S_ISCHR(stat_buf.st_mode))
        continue;

      // 打开查询设备名
      int joy_fd = open(current_path.c_str(), O_RDONLY);
      if (joy_fd == -1)
        continue;

      char current_joy_name[128];
      if (ioctl(joy_fd, JSIOCGNAME(sizeof(current_joy_name)), current_joy_name) < 0)
      {
        strncpy(current_joy_name, "Unknown", sizeof(current_joy_name));
      }
      close(joy_fd);

      ROS_INFO("Found joystick: %s (%s).", current_joy_name, current_path.c_str());

      // 字符串完全匹配则返回
      if (strcmp(current_joy_name, joy_name.c_str()) == 0)
      {
        closedir(dev_dir);
        return current_path;
      }
    }

    closedir(dev_dir);
    return "";
  }

public:
  Joystick() : nh_(), diagnostic_(), ff_fd_(-1) {}

  /**
   * @brief 接收来自 `joy/set_feedback` 的震动反馈消息，并更新 ff_effect
   * @note 这里只是设置待上传的效果（update_feedback_ 标记），实际写入在主循环中
   */
  void set_feedback(const sensor_msgs::JoyFeedbackArray::ConstPtr& msg)
  {
    if (ff_fd_ == -1) return;  // 震动设备未准备好则忽略

    size_t size = msg->array.size();
    for (size_t i = 0; i < size; i++)
    {
      // 仅处理 RUMBLE 类型（type==1），id==0/1 分别代表低频/高频通道
      if (msg->array[i].type == 1 && ff_fd_ != -1)
      {
        joy_effect_.direction = 0;       // 方向无关
        joy_effect_.type = FF_RUMBLE;    // 震动类型

        if (msg->array[i].id == 0) // 低频通道（强力）
          joy_effect_.u.rumble.strong_magnitude = (static_cast<float>(0xFFFFU)) * msg->array[i].intensity;
        else                        // 高频通道（弱力）
          joy_effect_.u.rumble.weak_magnitude   = (static_cast<float>(0xFFFFU)) * msg->array[i].intensity;

        joy_effect_.replay.length = 1000; // 持续 1000 ms
        joy_effect_.replay.delay  = 0;    // 立即触发

        update_feedback_ = true;          // 标记需要上传新效果
      }
    }
  }
  
  /**
   * @brief 主流程：
   * 1) 读取参数并做合法性检查（含 deadzone/coalesce/重复率等）。
   * 2) 打开 js 设备（必要时重试）与 event 设备（可选，用于 FF）。
   * 3) 进入循环：select 监听 + read 事件，组装 Joy 消息，按策略发布。
   * 4) 维护诊断与异常恢复（掉线后自动重连）。
   */
  int main(int argc, char **argv)
  {
    // 配置诊断
    diagnostic_.add("Joystick Driver Status", this, &Joystick::diagnostics);
    diagnostic_.setHardwareID("none");

    // ---- ROS 话题 ----
    pub_ = nh_.advertise<sensor_msgs::Joy>("joy", 1); // 发布 /joy
    ros::Subscriber sub = nh_.subscribe("joy/set_feedback", 10, &Joystick::set_feedback, this);

    // ---- 读取私有参数（~命名空间）----
    ros::NodeHandle nh_param("~");
    nh_param.param<std::string>("dev", joy_dev_, "/dev/input/js0");
    nh_param.param<std::string>("dev_ff", joy_dev_ff_, "/dev/input/event0");
    nh_param.param<std::string>("dev_name", joy_dev_name_, "");
    nh_param.param<double>("deadzone", deadzone_, 0.05);
    nh_param.param<double>("autorepeat_rate", autorepeat_rate_, 1);
    nh_param.param<double>("coalesce_interval", coalesce_interval_, 0.001);
    nh_param.param<bool>("default_trig_val", default_trig_val_, false);
    nh_param.param<bool>("sticky_buttons", sticky_buttons_, false);

    // ---- 参数检查与设备名优先匹配 ----
    if (!joy_dev_name_.empty())
    {
      std::string joy_dev_path = get_dev_by_joy_name(joy_dev_name_);
      if (joy_dev_path.empty())
      {
        ROS_ERROR("Couldn't find a joystick with name %s. Falling back to default device.", joy_dev_name_.c_str());
      }
      else
      {
        ROS_INFO("Using %s as joystick device.", joy_dev_path.c_str());
        joy_dev_ = joy_dev_path;
      }
    }

    if (autorepeat_rate_ > 1.0 / std::max(coalesce_interval_, 1e-9))
    {
      ROS_WARN("joy_node: autorepeat_rate (%f Hz) > 1/coalesce_interval (%f Hz) "
               "does not make sense. Timing behavior is not well defined.",
               autorepeat_rate_, 1.0 / std::max(coalesce_interval_, 1e-9));
    }

    // 兼容旧配置：若 deadzone >= 1，则按旧标度（/32767）换算到 [0,1]
    if (deadzone_ >= 1)
    {
      ROS_WARN("joy_node: deadzone >= 1 detected; dividing by 32767 for compatibility (deprecated).");
      deadzone_ /= 32767.0;
    }

    // 合法化边界
    if (deadzone_ > 0.9)
    {
      ROS_WARN("joy_node: deadzone (%f) > 0.9, clamping to 0.9", deadzone_);
      deadzone_ = 0.9;
    }
    if (deadzone_ < 0)
    {
      ROS_WARN("joy_node: deadzone (%f) < 0, clamping to 0", deadzone_);
      deadzone_ = 0;
    }
    if (autorepeat_rate_ < 0)
    {
      ROS_WARN("joy_node: autorepeat_rate (%f) < 0, set to 0", autorepeat_rate_);
      autorepeat_rate_ = 0;
    }
    if (coalesce_interval_ < 0)
    {
      ROS_WARN("joy_node: coalesce_interval (%f) < 0, set to 0", coalesce_interval_);
      coalesce_interval_ = 0;
    }

    // ---- 预计算缩放参数 ----
    const double autorepeat_interval = (autorepeat_rate_ > 0) ? (1.0 / autorepeat_rate_) : 0.0;
    const double scale = -1.0 / (1.0 - deadzone_) / 32767.0; // 负号：和历史约定一致（上推为负等）
    const double unscaled_deadzone = 32767.0 * deadzone_;    // 原始死区阈值（以原生整型刻度）

    // ---- 事件读取相关变量 ----
    js_event event;
    struct timeval tv;
    fd_set set;
    int joy_fd;
    event_count_ = 0;
    pub_count_ = 0;
    lastDiagTime_ = ros::Time::now().toSec();

    // ===================== 主循环（节点存活期）=====================
    while (nh_.ok())
    {
      open_ = false;
      diagnostic_.force_update();

      bool first_fault = true;

      // ---------- 尝试打开手柄设备（失败则 1s 重试）----------
      while (true)
      {
        ros::spinOnce();
        if (!nh_.ok()) goto cleanup;

        // 首次 open，随后 close 再 open：规避内核驱动初始状态不准的历史问题
        joy_fd = open(joy_dev_.c_str(), O_RDONLY);
        if (joy_fd != -1)
        {
          close(joy_fd);
          joy_fd = open(joy_dev_.c_str(), O_RDONLY);
        }

        if (joy_fd != -1) break;  // 打开成功

        if (first_fault)
        {
          ROS_ERROR("Couldn't open joystick %s. Will retry every second.", joy_dev_.c_str());
          first_fault = false;
        }
        sleep(1.0);
        diagnostic_.update();
      }

      // ---------- 可选：打开 FF 事件设备用于震动反馈 ----------
      if (!joy_dev_ff_.empty())
      {
        ff_fd_ = open(joy_dev_ff_.c_str(), O_RDWR);

        // 设置设备整体增益（0~100）
        int gain = 100;
        struct input_event ie;
        ie.type = EV_FF;
        ie.code = FF_GAIN;
        ie.value = 0xFFFFUL * gain / 100;
        if (write(ff_fd_, &ie, sizeof(ie)) == -1)
          ROS_WARN("Couldn't set gain on joystick force feedback: %s", strerror(errno));

        // 初始化一个 rumble 效果并上传（id 由内核回写）
        memset(&joy_effect_, 0, sizeof(joy_effect_));
        joy_effect_.id = -1;
        joy_effect_.direction = 0;
        joy_effect_.type = FF_RUMBLE;
        joy_effect_.u.rumble.strong_magnitude = 0;
        joy_effect_.u.rumble.weak_magnitude = 0;
        joy_effect_.replay.length = 1000;
        joy_effect_.replay.delay = 0;

        int ret = ioctl(ff_fd_, EVIOCSFF, &joy_effect_);
        (void)ret; // 忽略返回值（有些设备不支持）
      }

      // 读取实际设备名，仅用于日志
      char current_joy_name[128];
      if (ioctl(joy_fd, JSIOCGNAME(sizeof(current_joy_name)), current_joy_name) < 0)
        strncpy(current_joy_name, "Unknown", sizeof(current_joy_name));

      ROS_INFO("Opened joystick: %s (%s). deadzone_: %f.", joy_dev_.c_str(), current_joy_name, deadzone_);
      open_ = true;
      diagnostic_.force_update();

      // ---------- 事件循环（直到设备异常断开）----------
      bool tv_set = false;              // select 的超时是否设置
      bool publication_pending = false; // 是否因轴事件等待合并发布
      tv.tv_sec = 1;
      tv.tv_usec = 0;

      sensor_msgs::Joy joy_msg; // 当前帧要发布的 Joy 消息（断开后会重置）
      double val;               // 临时数值容器

      while (nh_.ok())
      {
        ros::spinOnce();

        bool publish_now = false;  // 立即发布
        bool publish_soon = false; // 很快发布（等待合并窗口）

        FD_ZERO(&set);
        FD_SET(joy_fd, &set);

        // select 等待读事件或超时（用于 autorepeat/coalesce）
        int select_out = select(joy_fd+1, &set, nullptr, nullptr, &tv);
        if (select_out == -1)
        {
          // 可能被信号打断，清空超时立即重试
          tv.tv_sec = 0;
          tv.tv_usec = 0;
          continue;
        }

        // 播放（触发）一次当前 rumble 效果；若收到了新强度则先更新效果再触发
        if (ff_fd_ != -1)
        {
          struct input_event start;
          start.type = EV_FF;
          start.code = joy_effect_.id; // 使用前面上传返回的 id
          start.value = 1;
          if (write(ff_fd_, (const void*) &start, sizeof(start)) == -1)
          {
            break; // 设备被拔出 / fd 失效
          }

          if (update_feedback_)
          {
            int ret = ioctl(ff_fd_, EVIOCSFF, &joy_effect_);
            (void)ret;
            update_feedback_ = false;
          }
        }

        // ---------- 如果有事件可读 ----------
        if (FD_ISSET(joy_fd, &set))
        {
          if (read(joy_fd, &event, sizeof(js_event)) == -1 && errno != EAGAIN)
          {
            break;  // 设备断开或异常
          }

          joy_msg.header.stamp = ros::Time().now();
          event_count_++;

          switch (event.type)
          {
          // ===== 按钮事件 =====
          case JS_EVENT_BUTTON:
          case JS_EVENT_BUTTON | JS_EVENT_INIT:
          {
            // 动态扩展按钮数组（按编号下标）
            if (event.number >= joy_msg.buttons.size())
            {
              size_t old_size = joy_msg.buttons.size();
              joy_msg.buttons.resize(event.number+1);
              for (size_t i = old_size; i < joy_msg.buttons.size(); i++)
                joy_msg.buttons[i] = 0.0;
            }

            // 粘滞按钮：按下就翻转 0/1；否则：按下=1，松开=0
            if (sticky_buttons_)
            {
              if (event.value == 1)
                joy_msg.buttons[event.number] = 1 - joy_msg.buttons[event.number];
            }
            else
            {
              joy_msg.buttons[event.number] = (event.value ? 1 : 0);
            }

            // 初始态事件（INIT）尽量等一等，合并一起发布；普通事件立刻发布
            if (!(event.type & JS_EVENT_INIT)) publish_now = true;
            else                               publish_soon = true;
            break;
          }

          // ===== 轴事件 =====
          case JS_EVENT_AXIS:
          case JS_EVENT_AXIS | JS_EVENT_INIT:
          {
            val = event.value;

            // 动态扩展轴数组
            if (event.number >= joy_msg.axes.size())
            {
              size_t old_size = joy_msg.axes.size();
              joy_msg.axes.resize(event.number+1);
              for (size_t i = old_size; i < joy_msg.axes.size(); i++)
                joy_msg.axes[i] = 0.0;
            }

            // default_trig_val_ 用于兼容旧触发器行为（两种路径几乎一致）
            if (default_trig_val_)
            {
              // 平滑死区：将 [-dz, dz] 压为 0，超出部分去掉 dz 再线性缩放
              if (val >  unscaled_deadzone)      val -= unscaled_deadzone;
              else if (val < -unscaled_deadzone) val += unscaled_deadzone;
              else                                val  = 0;

              joy_msg.axes[event.number] = val * scale;
              publish_soon = true; // 轴一般等待合并
              break;
            }
            else
            {
              // 非 INIT 事件才更新（INIT 只用于初始化，不一定反映当前物理值）
              if (!(event.type & JS_EVENT_INIT))
              {
                if (val >  unscaled_deadzone)      val -= unscaled_deadzone;
                else if (val < -unscaled_deadzone) val += unscaled_deadzone;
                else                                val  = 0;

                joy_msg.axes[event.number] = val * scale;
              }
              publish_soon = true;
              break;
            }
          }

          // ===== 未知事件类型 =====
          default:
            ROS_WARN("joy_node: Unknown event type. "
                     "time=%u, value=%d, type=%Xh, number=%d",
                     event.time, event.value, event.type, event.number);
            break;
          }
        }
        // ---------- 没有可读事件但设置了超时（意味着到时了） ----------
        else if (tv_set)
        {
          joy_msg.header.stamp = ros::Time().now();
          publish_now = true; // 到时触发（用于 autorepeat 或合并窗口结束）
        }

        // ---------- 执行发布 ----------
        if (publish_now)
        {
          // 假定初始化事件已到齐，此时发布快照
          joy_msg.header.stamp = ros::Time().now();
          joy_msg.header.frame_id = joy_dev_.c_str(); // 将设备路径放到 frame_id，便于溯源

          pub_.publish(joy_msg);

          // 重置发布状态
          publish_now = false;
          tv_set = false;
          publication_pending = false;
          publish_soon = false;
          pub_count_++;
        }

        // 若刚发生轴事件，则启动“短合并窗口”计时，尽量把短时间多事件合并成一帧
        if (!publication_pending && publish_soon)
        {
          tv.tv_sec = trunc(coalesce_interval_);
          tv.tv_usec = (coalesce_interval_ - tv.tv_sec) * 1e6;
          publication_pending = true;
          tv_set = true;
        }

        // 若当前没有定时器且开启了自动重复，则启动重复发布计时
        if (!tv_set && autorepeat_rate_ > 0)
        {
          tv.tv_sec = trunc(autorepeat_interval);
          tv.tv_usec = (autorepeat_interval - tv.tv_sec) * 1e6;
          tv_set = true;
        }

        // 兜底超时，避免 select 阻塞太久
        if (!tv_set)
        {
          tv.tv_sec = 1;
          tv.tv_usec = 0;
        }

        diagnostic_.update(); // 更新诊断（带速率统计）
      } // —— 单次设备打开下的事件循环结束（发生错误或断开）

      // 清理文件描述符并尝试重连
      close(ff_fd_);
      close(joy_fd);
      ros::spinOnce();
      if (nh_.ok())
        ROS_ERROR("Connection to joystick device lost unexpectedly. Will reopen.");
    } // —— while(nh_.ok())

  cleanup:
    ROS_INFO("joy_node shut down.");
    return 0;
  }
};

// ===== 程序入口 =====
int main(int argc, char **argv)
{
  ros::init(argc, argv, "joy_node");
  Joystick j;
  return j.main(argc, argv);
}
