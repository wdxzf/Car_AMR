#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Joy.h>

class XboxJoyControl
{
public:
  XboxJoyControl()
  {
    ros::NodeHandle pnh("~");

    // ===== 轴映射 =====
    pnh.param("axis_linear",  axis_linear_,  1);  // 左摇杆 Y
    pnh.param("axis_angular", axis_angular_, 0);  // 左摇杆 X
    pnh.param("axis_acc_x",   axis_acc_x_,   3);  // 右摇杆 Y
    pnh.param("axis_acc_z",   axis_acc_z_,   4);  // 右摇杆 X
    pnh.param("axis_enable",  axis_enable_,  2);  // RT 左扳机

    // ===== 速度参数 =====
    pnh.param("max_linear",  max_linear_,  0.3);
    pnh.param("max_angular", max_angular_, 1.0);

    // RT 触发阈值（Xbox：-1 未按，+1 按下）
    pnh.param("enable_threshold", enable_threshold_, -0.5);

    cmd_pub_ = nh_.advertise<geometry_msgs::Twist>("cmd_vel", 1);
    joy_sub_ = nh_.subscribe("joy", 10, &XboxJoyControl::joyCallback, this);
  }

private:
  ros::NodeHandle nh_;
  ros::Subscriber joy_sub_;
  ros::Publisher  cmd_pub_;

  int axis_linear_;
  int axis_angular_;
  int axis_acc_x_;
  int axis_acc_z_;
  int axis_enable_;

  double max_linear_;
  double max_angular_;
  double enable_threshold_;

  inline double getAxis(const sensor_msgs::Joy::ConstPtr& joy, int index)
  {
    if (index >= 0 && index < joy->axes.size())
      return joy->axes[index];
    return 0.0;
  }

  void joyCallback(const sensor_msgs::Joy::ConstPtr& joy)
  {
    geometry_msgs::Twist cmd;

    // ===== RT 使能判断 =====
    double enable_val = getAxis(joy, axis_enable_);

    // RT 没按下 → 强制停车
    if (enable_val > enable_threshold_)
    {
      cmd_pub_.publish(cmd);  // 默认全 0
      return;
    }

    // ===== 正常控制 =====
    double lin = getAxis(joy, axis_linear_);
    double ang = getAxis(joy, axis_angular_);

    double acc_x = getAxis(joy, axis_acc_x_) + 1.0; // [0,2]
    double acc_z = getAxis(joy, axis_acc_z_) + 1.0;

    cmd.linear.x  = lin * max_linear_  * acc_x;
    cmd.angular.z = ang * max_angular_ * acc_z;

    cmd_pub_.publish(cmd);
  }
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "joy_control");
  XboxJoyControl node;
  ros::spin();
  return 0;
}
