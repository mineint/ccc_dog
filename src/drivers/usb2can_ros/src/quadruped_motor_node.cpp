#include "usb2can_ros/Tangair_usb2can.h"

int main(int argc, char ** argv)
{
  // 电机驱动节点入口：启动 ROS 2 后创建 USB2CAN 驱动节点并进入回调循环。
  rclcpp::init(argc, argv);
  auto node = std::make_shared<usb2can_ros::TangairUsb2CanNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
