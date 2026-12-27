#ifndef RM_DECISION_IS_ROBOT_IN_HPP_
#define RM_DECISION_IS_ROBOT_IN_HPP_

#include <behaviortree_cpp/decorator_node.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav2_util/robot_utils.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <visualization_msgs/msg/marker.hpp>

#include <map>
#include <vector>

namespace rm_decision
{

class IsRobotIn : public BT::DecoratorNode
{
public:
  IsRobotIn(const std::string& name,
            const BT::NodeConfig& config,
            std::shared_ptr<rclcpp::Node> node,
            std::shared_ptr<tf2_ros::Buffer> tf_buffer,
            std::shared_ptr<tf2_ros::TransformListener> tf_listener);

  static BT::PortsList providedPorts();

protected:
  BT::NodeStatus tick() override;

private:
  bool isPointInPolygon(const geometry_msgs::msg::Point& p,
                        const std::vector<geometry_msgs::msg::Point>& poly);

  void publishVisualization(const std::string& zone_name,
                           const std::vector<geometry_msgs::msg::Point>& vertices,
                           bool is_inside);

  void loadZonesFromParameters();

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::string global_frame_;
  std::string base_frame_;

  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;

  std::map<std::string, std::vector<geometry_msgs::msg::Point>> zones_map_;
};

} // namespace rm_decision

#endif