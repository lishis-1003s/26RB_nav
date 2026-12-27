#ifndef RM_DECISION_POSTURE_SWITCHING_PUBLISHER_HPP_
#define RM_DECISION_POSTURE_SWITCHING_PUBLISHER_HPP_

#include <behaviortree_cpp/action_node.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int8.hpp>

namespace rm_decision
{

class PostureSwitchingPublisher : public BT::SyncActionNode
{
public:
  PostureSwitchingPublisher(const std::string& name,
                            const BT::NodeConfig& config,
                            std::shared_ptr<rclcpp::Node> node);

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts();

private:
  std::shared_ptr<rclcpp::Node> node_;

  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr posture_pub_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr decision_pub_;

  std::optional<int8_t> last_posture_cmd_;
  std::optional<int8_t> last_decision_flag_;
};

} // namespace rm_decision

#endif