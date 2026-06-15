#ifndef USB2CAN_ROS_USB2CAN_ROS_H_
#define USB2CAN_ROS_USB2CAN_ROS_H_

#include "usb2can_ros/Tangair_usb2can.h"

namespace usb2can_ros
{

// 兼容旧命名，方便历史代码继续通过 USB2CAN_ROS_Node 引用当前驱动节点类型。
using USB2CAN_ROS_Node = TangairUsb2CanNode;

}  // namespace usb2can_ros

#endif  // USB2CAN_ROS_USB2CAN_ROS_H_
