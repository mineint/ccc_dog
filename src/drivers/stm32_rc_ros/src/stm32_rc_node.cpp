#include <cerrno>
#include <chrono>
#include <cstring>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include <stm32_rc_ros/msg/rc_state.hpp>
#include <stm32_rc_ros/msg/stm32_command.hpp>
#include <stm32_rc_ros/stm32_rc_serial.hpp>

namespace
{

}  // namespace

class Stm32RcNode : public rclcpp::Node
{
public:
  Stm32RcNode()
  : Node("stm32_rc_node")
  {
    device_ = declare_parameter<std::string>("device", "/dev/ttyACM0");
    baud_ = declare_parameter<int>("baud", 115200);
    frame_id_ = declare_parameter<std::string>("frame_id", "rc");
    raw_topic_ = declare_parameter<std::string>("raw_topic", "/rc/raw");
    joy_topic_ = declare_parameter<std::string>("joy_topic", "/joy");
    command_topic_ = declare_parameter<std::string>("command_topic", "/stm32_rc/command");
    enable_rc_receive_ = declare_parameter<bool>("enable_rc_receive", true);
    publish_joy_ = declare_parameter<bool>("publish_joy", true);
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 100.0);
    channel_center_ = declare_parameter<double>("channel_center", 50.0);
    channel_range_ = declare_parameter<double>("channel_range", 50.0);
    stale_timeout_sec_ = declare_parameter<double>("stale_timeout_sec", 0.25);
    print_packets_ = declare_parameter<bool>("print_packets", false);
    print_tx_packets_ = declare_parameter<bool>("print_tx_packets", true);

    ch_vy_ = declare_parameter<int>("ch_vy", 4);
    ch_vx_ = declare_parameter<int>("ch_vx", 3);
    ch_yaw_ = declare_parameter<int>("ch_yaw", 1);
    scale_vy_ = declare_parameter<double>("scale_vy", 1.0);
    scale_vx_ = declare_parameter<double>("scale_vx", 1.0);
    scale_yaw_ = declare_parameter<double>("scale_yaw", 1.0);
    invert_vy_ = declare_parameter<bool>("invert_vy", true);
    invert_vx_ = declare_parameter<bool>("invert_vx", false);
    invert_yaw_ = declare_parameter<bool>("invert_yaw", true);

    s2_passive_ = declare_parameter<int>("s2_passive", 1);
    s2_stand_ = declare_parameter<int>("s2_stand", 0);
    s2_policy_ = declare_parameter<int>("s2_policy", 3);
    s3_getdown_ = declare_parameter<int>("s3_getdown", 0);
    s3_getup_ = declare_parameter<int>("s3_getup", 1);

    raw_pub_ = create_publisher<stm32_rc_ros::msg::RcState>(raw_topic_, rclcpp::SensorDataQoS());
    if (publish_joy_) {
      joy_pub_ = create_publisher<sensor_msgs::msg::Joy>(joy_topic_, rclcpp::SensorDataQoS());
    }
    command_sub_ = create_subscription<stm32_rc_ros::msg::Stm32Command>(
      command_topic_,
      rclcpp::SystemDefaultsQoS(),
      std::bind(&Stm32RcNode::commandCallback, this, std::placeholders::_1));

    openSerial();

    const double safe_rate = std::max(1.0, publish_rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / safe_rate)),
      std::bind(&Stm32RcNode::timerCallback, this));
  }

  ~Stm32RcNode() override
  {
    serial_.Close();
  }

private:
  void openSerial()
  {
    std::string error_message;
    if (!serial_.Open(device_, baud_, &error_message)) {
      RCLCPP_ERROR(get_logger(), "%s", error_message.c_str());
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "STM32 RC opened on %s at %d baud. raw_topic=%s joy_topic=%s publish_joy=%s enable_rc_receive=%s",
      device_.c_str(),
      baud_,
      raw_topic_.c_str(),
      joy_topic_.c_str(),
      publish_joy_ ? "true" : "false",
      enable_rc_receive_ ? "true" : "false");
  }

  void commandCallback(const stm32_rc_ros::msg::Stm32Command::SharedPtr msg)
  {
    if (!serial_.IsOpen()) {
      RCLCPP_WARN(get_logger(), "Ignoring STM32 command 0x%02X because serial is not open", msg->command_id);
      return;
    }

    std::string error_message;
    if (!serial_.WriteCommand(msg->command_id, &error_message))
    {
      RCLCPP_ERROR(
        get_logger(),
        "Failed to send STM32 command 0x%02X: %s",
        msg->command_id,
        error_message.c_str());
      return;
    }

    if (print_tx_packets_) {
      RCLCPP_INFO(
        get_logger(),
        "Sent STM32 command 0x%02X as frame [0x%02X 0x%02X 0x%02X]",
        msg->command_id,
        stm32_rc_ros::kCommandHeader,
        msg->command_id,
        stm32_rc_ros::kCommandTail);
    }
  }

  void timerCallback()
  {
    if (!enable_rc_receive_) {
      return;
    }
    readSerial();
    publishOutputs();
  }

  void readSerial()
  {
    if (!serial_.IsOpen()) {
      return;
    }

    std::string error_message;
    if (serial_.Poll(&error_message)) {
      has_packet_ = true;
      last_packet_time_ = now();

      if (print_packets_) {
        const auto &packet = serial_.latest_packet();
        RCLCPP_INFO(
          get_logger(),
          "STM32 RC ch=(%u,%u,%u,%u) sw=(%u,%u,%u,%u,%u,%u)",
          packet.channels[0], packet.channels[1], packet.channels[2], packet.channels[3],
          packet.switches[0], packet.switches[1], packet.switches[2],
          packet.switches[3], packet.switches[4], packet.switches[5]);
      }
    }

    if (!error_message.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "%s", error_message.c_str());
    }
  }

  float channelValue(int channel, bool invert) const
  {
    const auto &packet = serial_.latest_packet();
    if (channel < 1 || channel > static_cast<int>(packet.channels.size())) {
      return 0.0f;
    }
    return stm32_rc_ros::NormalizeChannel(packet.channels[channel - 1], channel_center_, channel_range_, invert);
  }

  float scaledChannelValue(int channel, bool invert, double scale) const
  {
    return static_cast<float>(channelValue(channel, invert) * scale);
  }

  void publishOutputs()
  {
    const auto &packet = serial_.latest_packet();
    const bool fresh = has_packet_ &&
      stale_timeout_sec_ > 0.0 &&
      (now() - last_packet_time_).seconds() <= stale_timeout_sec_;
    const bool usable = has_packet_ && (stale_timeout_sec_ <= 0.0 || fresh);

    stm32_rc_ros::msg::RcState raw_msg;
    raw_msg.header.stamp = now();
    raw_msg.header.frame_id = frame_id_;
    raw_msg.raw_packet = packet.raw_packet;
    raw_msg.channels.assign(packet.channels.begin(), packet.channels.end());
    raw_msg.switches.assign(packet.switches.begin(), packet.switches.end());
    raw_msg.fresh = usable;
    raw_pub_->publish(raw_msg);

    if (!publish_joy_ || !joy_pub_) {
      return;
    }

    sensor_msgs::msg::Joy joy_msg;
    joy_msg.header = raw_msg.header;
    joy_msg.axes.assign(4, 0.0f);
    joy_msg.buttons.assign(6, 0);

    if (usable) {
      joy_msg.axes[0] = scaledChannelValue(ch_vy_, invert_vy_, scale_vy_);
      joy_msg.axes[1] = scaledChannelValue(ch_vx_, invert_vx_, scale_vx_);
      joy_msg.axes[2] = scaledChannelValue(ch_yaw_, invert_yaw_, scale_yaw_);

      joy_msg.buttons[3] = stm32_rc_ros::SwitchEquals(packet.switches[1], s2_passive_) ? 1 : 0;
      joy_msg.buttons[1] = stm32_rc_ros::SwitchEquals(packet.switches[1], s2_policy_) ? 1 : 0;
      joy_msg.buttons[0] =
        stm32_rc_ros::SwitchEquals(packet.switches[1], s2_stand_) &&
        stm32_rc_ros::SwitchEquals(packet.switches[2], s3_getup_) ? 1 : 0;
      joy_msg.buttons[2] =
        stm32_rc_ros::SwitchEquals(packet.switches[1], s2_stand_) &&
        stm32_rc_ros::SwitchEquals(packet.switches[2], s3_getdown_) ? 1 : 0;
    }

    joy_pub_->publish(joy_msg);
  }

  std::string device_;
  std::string frame_id_;
  std::string raw_topic_;
  std::string joy_topic_;
  std::string command_topic_;
  bool enable_rc_receive_ = true;
  int baud_ = 115200;
  bool publish_joy_ = true;
  double publish_rate_hz_ = 100.0;
  double channel_center_ = 50.0;
  double channel_range_ = 50.0;
  double stale_timeout_sec_ = 0.25;
  bool print_packets_ = false;
  bool print_tx_packets_ = true;

  int ch_vy_ = 4;
  int ch_vx_ = 3;
  int ch_yaw_ = 1;
  double scale_vy_ = 1;
  double scale_vx_ = 1;
  double scale_yaw_ = 1;
  bool invert_vy_ = true;
  bool invert_vx_ = false;
  bool invert_yaw_ = true;

  int s2_passive_ = 1;
  int s2_stand_ = 0;
  int s2_policy_ = 3;
  int s3_getdown_ = 0;
  int s3_getup_ = 1;

  stm32_rc_ros::Stm32RcSerial serial_;
  bool has_packet_ = false;
  rclcpp::Time last_packet_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<stm32_rc_ros::msg::RcState>::SharedPtr raw_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
  rclcpp::Subscription<stm32_rc_ros::msg::Stm32Command>::SharedPtr command_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Stm32RcNode>());
  rclcpp::shutdown();
  return 0;
}
