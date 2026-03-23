#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/Twist.h>

/// @brief 该节点用于将 TwistStamped 类型消息转换为 Twist 类型消息
///        即：去掉时间戳，只保留线速度与角速度部分
///        输入话题：/twist_raw （geometry_msgs/TwistStamped）
///        输出话题：/cmd_vel   （geometry_msgs/Twist）
class Twist_transform
{
public:
  Twist_transform();   // 构造函数：初始化订阅者和发布者
  ~Twist_transform();  // 析构函数：节点退出时自动发布停止指令

private:
  /// @brief 回调函数，当接收到 /twist_raw 消息时执行
  /// @param msg 输入的 TwistStamped 消息指针（包含 twist 数据和时间戳）
  void twistCmdCallback(const geometry_msgs::TwistStampedConstPtr& msg);

  ros::Publisher twist_pub_;    // 发布者：发布 /cmd_vel 话题（Twist 类型）
  ros::Subscriber twist_sub_;   // 订阅者：订阅 /twist_raw 话题（TwistStamped 类型）
  ros::NodeHandle nh;           // 节点句柄：管理 ROS 通信接口
};

/// @brief 构造函数：初始化发布者和订阅者
Twist_transform::Twist_transform()
{

    // 发布 /cmd_vel 话题，消息类型为 geometry_msgs::Twist 队列长度为 10

    twist_pub_ = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);

    // 订阅 /twist_raw 话题，消息类型为 geometry_msgs::TwistStamped
    // 当接收到消息时，调用 twistCmdCallback 回调函数
    // 第四个参数 this 表示该回调是类成员函数
    twist_sub_ = nh.subscribe<geometry_msgs::TwistStamped>(
        "/twist_raw", 10, &Twist_transform::twistCmdCallback, this);
}

/// @brief 析构函数：节点关闭时发布一个“停止”指令，确保小车安全停止
Twist_transform::~Twist_transform()
{
    geometry_msgs::Twist twist;

    // 设置线速度和角速度全为 0
    twist.linear.x = 0;
    twist.linear.y = 0;  
    twist.linear.z = 0;
    twist.angular.x = 0; 
    twist.angular.y = 0; 
    twist.angular.z = 0;

    twist_pub_.publish(twist);// 发布停止消息
}

/// @brief 回调函数：接收 TwistStamped，提取其中的 Twist 并重新发布
/// @param msg 输入的 TwistStamped 消息指针
void Twist_transform::twistCmdCallback(const geometry_msgs::TwistStampedConstPtr& msg)
{
    geometry_msgs::Twist twist = msg->twist;// 提取 twist 内容（线速度、角速度）
    twist_pub_.publish(twist);// 发布到 /cmd_vel
    ROS_INFO("Transform Success !"); // 打印提示信息（频率高时会刷屏，可用 ROS_DEBUG 或限频输出）
}

/// @brief 主函数入口
int main(int argc, char **argv)
{
    ros::init(argc, argv, "twist_transform");// 初始化 ROS 节点，节点名为 twist_transform
    Twist_transform Twist_transform;// 创建类对象，自动调用构造函数完成订阅与发布的初始化
    ros::spin();// 循环等待回调函数执行（阻塞）
    // 程序退出时会自动调用析构函数
}
