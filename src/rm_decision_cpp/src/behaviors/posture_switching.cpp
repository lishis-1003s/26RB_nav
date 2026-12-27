#include "rm_decision_cpp/behaviors/posture_switching.hpp"

namespace rm_decision
{

PostureSwitchingPublisher::PostureSwitchingPublisher(
    const std::string& name,
    const BT::NodeConfig& config,
    std::shared_ptr<rclcpp::Node> node)
: BT::SyncActionNode(name, config), node_(node)
{
  posture_pub_ = node_->create_publisher<std_msgs::msg::Int8>(
      "/posture_switching",
      rclcpp::QoS(1).transient_local());

  decision_pub_ = node_->create_publisher<std_msgs::msg::Int8>(
      "/decision_flag",
      rclcpp::QoS(1).transient_local());
}

BT::NodeStatus PostureSwitchingPublisher::tick()
{
  // ====== 姿态切换 ======
  auto posture_cmd = getInput<int8_t>("posture_cmd");
  if (posture_cmd) {
    int8_t value = posture_cmd.value();
    if (!last_posture_cmd_ || value != last_posture_cmd_) {
      std_msgs::msg::Int8 msg;
      msg.data = value;
      posture_pub_->publish(msg);

      RCLCPP_INFO(node_->get_logger(),
                  "[PostureSwitching] posture_cmd: %d",
                  static_cast<int>(value));

      last_posture_cmd_ = value;
    }
  }

  // ====== 决策标志位 ======
  auto decision_flag = getInput<int8_t>("decision_flag");
  if (decision_flag) {
    int8_t value = decision_flag.value();
    if (!last_decision_flag_ || value != last_decision_flag_) {
      std_msgs::msg::Int8 msg;
      msg.data = value;
      decision_pub_->publish(msg);

      RCLCPP_INFO(node_->get_logger(),
                  "[PostureSwitching] decision_flag: %d",
                  static_cast<int>(value));

      last_decision_flag_ = value;
    }
  }

  return BT::NodeStatus::SUCCESS;
}

BT::PortsList PostureSwitchingPublisher::providedPorts()
{
  return {
    BT::InputPort<int8_t>("posture_cmd", "Posture switching value"),
    BT::InputPort<int8_t>("decision_flag", "Decision flag value")
  };
}

} // namespace rm_decision