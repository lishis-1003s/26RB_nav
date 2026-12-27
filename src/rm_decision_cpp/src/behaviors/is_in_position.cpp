#include "rm_decision_cpp/behaviors/is_in_position.hpp"
#include <cmath>

namespace rm_decision
{

IsInPosition::IsInPosition(const std::string& name, const NodeConfig& config,
                               std::shared_ptr<rclcpp::Node> node,
                               std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                               std::shared_ptr<tf2_ros::TransformListener> tf_listener)
    : DecoratorNode(name, config), node_(node), tf_buffer_(tf_buffer), tf_listener_(tf_listener)
{
   
    node_->get_parameter_or<std::string>("global_frame", global_frame_, "map");
    node_->get_parameter_or<std::string>("base_frame", base_frame_, "base_link");
    
   
    marker_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("zone_marker", 10);
}

NodeStatus IsInPosition::tick()
{
    
    auto p1 = getInput<geometry_msgs::msg::PoseStamped>("p1");
    auto p2 = getInput<geometry_msgs::msg::PoseStamped>("p2");
    auto p3 = getInput<geometry_msgs::msg::PoseStamped>("p3");
    auto p4 = getInput<geometry_msgs::msg::PoseStamped>("p4");

    if (!p1 || !p2 || !p3 || !p4) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[%s] 缺少 P1-P4 坐标输入", this->name().c_str());
        return NodeStatus::FAILURE;
    }

    
    geometry_msgs::msg::PoseStamped check_pose;
    auto target_input = getInput<geometry_msgs::msg::PoseStamped>("target_position");
    
    if (target_input && target_input.value().header.frame_id != "") {
        check_pose = target_input.value();
    } else {
        if (!nav2_util::getCurrentPose(check_pose, *tf_buffer_, global_frame_, base_frame_, 0.1)) {
            return NodeStatus::FAILURE;
        }
    }

    
    bool is_inside = isPointInParallelogram(check_pose, p1.value(), p2.value(), p3.value(), p4.value());
    
    
    publishMarker(p1.value(), p2.value(), p3.value(), p4.value(), is_inside);

    
    if (is_inside) {
        
        config().blackboard->set("zone_detection_time", node_->now());
        
        if (child_node_) {
            return child_node_->executeTick();
        }
        return NodeStatus::SUCCESS;
    }

   
    return NodeStatus::FAILURE;
}

void IsInPosition::publishMarker(const geometry_msgs::msg::PoseStamped& p1,
                                 const geometry_msgs::msg::PoseStamped& p2,
                                 const geometry_msgs::msg::PoseStamped& p3,
                                 const geometry_msgs::msg::PoseStamped& p4,
                                 bool is_inside)
{
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = global_frame_;
    marker.header.stamp = node_->now();
    marker.ns = this->name();
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    
    marker.scale.x = 0.05; 
    marker.color.a = 0.8; 
    if (is_inside) {
        marker.color.g = 1.0; 
    } else {
        marker.color.r = 1.0; 
    }

    marker.points.push_back(p1.pose.position);
    marker.points.push_back(p2.pose.position);
    marker.points.push_back(p3.pose.position);
    marker.points.push_back(p4.pose.position);
    marker.points.push_back(p1.pose.position);

    marker_pub_->publish(marker);
}

bool IsInPosition::isPointInParallelogram(const geometry_msgs::msg::PoseStamped& point,
                                           const geometry_msgs::msg::PoseStamped& p1,
                                           const geometry_msgs::msg::PoseStamped& p2,
                                           const geometry_msgs::msg::PoseStamped& p3,
                                           const geometry_msgs::msg::PoseStamped& p4)
{
    auto crossProduct = [](const geometry_msgs::msg::PoseStamped& a, const geometry_msgs::msg::PoseStamped& b, 
                          const geometry_msgs::msg::PoseStamped& p) -> double {
        return (b.pose.position.x - a.pose.position.x) * (p.pose.position.y - a.pose.position.y) - 
               (b.pose.position.y - a.pose.position.y) * (p.pose.position.x - a.pose.position.x);
    };

    double c1 = crossProduct(p1, p2, point);
    double c2 = crossProduct(p2, p3, point);
    double c3 = crossProduct(p3, p4, point);
    double c4 = crossProduct(p4, p1, point);

    return (c1 >= 0 && c2 >= 0 && c3 >= 0 && c4 >= 0) || (c1 <= 0 && c2 <= 0 && c3 <= 0 && c4 <= 0);
}

PortsList IsInPosition::providedPorts()
{
    return {
        InputPort<geometry_msgs::msg::PoseStamped>("p1"),
        InputPort<geometry_msgs::msg::PoseStamped>("p2"),
        InputPort<geometry_msgs::msg::PoseStamped>("p3"),
        InputPort<geometry_msgs::msg::PoseStamped>("p4"),
        InputPort<geometry_msgs::msg::PoseStamped>("target_position")
    };
}

} // end namespace rm_decision

