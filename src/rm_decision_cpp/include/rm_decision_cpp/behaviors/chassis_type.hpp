#ifndef RM_DECISION_CHASSIS_TYPE_PUBLISHER_HPP_
#define RM_DECISION_CHASSIS_TYPE_PUBLISHER_HPP_

#include "behaviortree_cpp/bt_factory.h"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int8.hpp>

namespace rm_decision
{

class ChassisTypePublisher : public BT::SyncActionNode
{
public:
  ChassisTypePublisher(const std::string& name,
                       const BT::NodeConfig& config,
                       std::shared_ptr<rclcpp::Node> node);

  ~ChassisTypePublisher() override = default;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts();

private:
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr chassis_type_pub_;

  // 
  int8_t last_chassis_cmd_{ -1 };
};

} // namespace rm_decision

#endif