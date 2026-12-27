#include "behavior_ext_plugins/back_up_twz_free_action.hpp"
#include <cmath>
#include <algorithm>
#include "nav2_util/robot_utils.hpp"
#include "tf2/utils.h"

namespace nav2_behaviors
{

void BackUpTwzFree::onConfigure()
{
  auto node = this->node_.lock(); // 确保 node_ 被正确锁定
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  // 使用 this->logger_ 访问基类成员
  nav2_util::declare_parameter_if_not_declared(node, "robot_radius", rclcpp::ParameterValue(0.35));
  node->get_parameter("robot_radius", robot_radius_);

  nav2_util::declare_parameter_if_not_declared(node, "max_radius", rclcpp::ParameterValue(1.0));
  node->get_parameter("max_radius", max_radius_);

  nav2_util::declare_parameter_if_not_declared(node, "cost_threshold", rclcpp::ParameterValue(100.0));
  node->get_parameter("cost_threshold", cost_threshold_);

  nav2_util::declare_parameter_if_not_declared(node, "visualization", rclcpp::ParameterValue(true));
  node->get_parameter("visualization", visualization_);

  nav2_util::declare_parameter_if_not_declared(node, "local_service_name", rclcpp::ParameterValue(std::string("local_costmap/get_costmap")));
  node->get_parameter("local_service_name", local_service_name_);

  nav2_util::declare_parameter_if_not_declared(node, "global_service_name", rclcpp::ParameterValue(std::string("global_costmap/get_costmap")));
  node->get_parameter("global_service_name", global_service_name_);

  local_costmap_client_ = node->create_client<nav2_msgs::srv::GetCostmap>(local_service_name_);
  global_costmap_client_ = node->create_client<nav2_msgs::srv::GetCostmap>(global_service_name_);
  marker_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>("back_up_twz_free_markers", 1);
}

Status BackUpTwzFree::onRun(const std::shared_ptr<const BackUpAction::Goal> command)
{
  // 使用 this->tf_, this->global_frame_ 等基类受保护成员
  if (!nav2_util::getCurrentPose(initial_pose_, *this->tf_, this->global_frame_, this->robot_base_frame_, this->transform_tolerance_)) {
    return Status::FAILED;
  }

  auto request = std::make_shared<nav2_msgs::srv::GetCostmap::Request>();
  auto local_future = local_costmap_client_->async_send_request(request);
  auto global_future = global_costmap_client_->async_send_request(request);

  if (local_future.wait_for(std::chrono::milliseconds(500)) == std::future_status::timeout ||
      global_future.wait_for(std::chrono::milliseconds(500)) == std::future_status::timeout) {
    return Status::FAILED;
  }

  auto l_map = local_future.get()->map;
  auto g_map = global_future.get()->map;

  double px = initial_pose_.pose.position.x;
  double py = initial_pose_.pose.position.y;
  double yaw = tf2::getYaw(initial_pose_.pose.orientation);

  auto get_combined_cost = [&](double x, double y) -> unsigned char {
    auto get_single_cost = [](double x, double y, const nav2_msgs::msg::Costmap& map) -> unsigned char {
      int gx = std::floor((x - map.metadata.origin.position.x) / map.metadata.resolution);
      int gy = std::floor((y - map.metadata.origin.position.y) / map.metadata.resolution);
      if (gx < 0 || gy < 0 || gx >= (int)map.metadata.size_x || gy >= (int)map.metadata.size_y) return 255;
      return map.data[gx + gy * map.metadata.size_x];
    };
    return std::max(get_single_cost(x, y, l_map), get_single_cost(x, y, g_map));
  };

  unsigned char start_cost = get_combined_cost(px, py);
  bool found = false;
  double best_tx = 0, best_ty = 0;

  for (double dist = 0.1; dist <= max_radius_ && !found; dist += 0.08) {
    for (double angle = 0; angle < 2 * M_PI; angle += (15.0 * M_PI / 180.0)) {
      double tx = px + dist * std::cos(angle);
      double ty = py + dist * std::sin(angle);
      bool blocked = false;
      bool has_escaped_lethal = (start_cost < 253); 
      unsigned char end_cost = 255;

      int steps = std::max(4, static_cast<int>(dist / g_map.metadata.resolution));
      for (int s = 1; s <= steps; ++s) {
        double r = static_cast<double>(s) / steps;
        unsigned char current_cost = get_combined_cost(px + r*(tx-px), py + r*(ty-py));
        if (has_escaped_lethal && current_cost >= 253) { blocked = true; break; }
        if (current_cost < 253) has_escaped_lethal = true;
        if (s == steps) end_cost = current_cost;
      }
      if (!blocked && end_cost < start_cost) {
        best_tx = tx; best_ty = ty; found = true; break;
      }
    }
  }

  if (found) {
    double angle_diff = std::atan2(best_ty - py, best_tx - px) - yaw;
    while (angle_diff > M_PI) angle_diff -= 2 * M_PI;
    while (angle_diff < -M_PI) angle_diff += 2 * M_PI;

    twist_x_ = std::cos(angle_diff) * command->speed;
    twist_y_ = std::sin(angle_diff) * command->speed;
    command_x_ = std::hypot(best_tx - px, best_ty - py);
    end_time_ = this->clock_->now() + rclcpp::Duration::from_seconds(1.5);

    if (visualization_) publishMarkers(best_tx, best_ty);
    return Status::SUCCEEDED;
  }

  return Status::FAILED;
}

Status BackUpTwzFree::onCycleUpdate()
{
  geometry_msgs::msg::PoseStamped current_pose;
  if (!nav2_util::getCurrentPose(current_pose, *this->tf_, this->global_frame_, this->robot_base_frame_, this->transform_tolerance_)) {
    return Status::FAILED;
  }

  double dist = std::hypot(current_pose.pose.position.x - initial_pose_.pose.position.x,
                           current_pose.pose.position.y - initial_pose_.pose.position.y);

  if (dist >= command_x_ || this->clock_->now() >= end_time_) {
    this->stopRobot();
    return Status::SUCCEEDED;
  }

  auto cmd = std::make_unique<geometry_msgs::msg::Twist>();
  cmd->linear.x = twist_x_;
  cmd->linear.y = twist_y_;
  this->vel_pub_->publish(std::move(cmd));
  return Status::RUNNING;
}

void BackUpTwzFree::publishMarkers(double tx, double ty)
{
  visualization_msgs::msg::MarkerArray ma;
  visualization_msgs::msg::Marker m;
  m.header.frame_id = this->global_frame_;
  m.header.stamp = this->clock_->now();
  m.ns = "escape_vector"; m.id = 0;
  m.type = visualization_msgs::msg::Marker::ARROW;
  m.action = visualization_msgs::msg::Marker::ADD;
  geometry_msgs::msg::Point p1, p2;
  p1.x = initial_pose_.pose.position.x; p1.y = initial_pose_.pose.position.y; p1.z = 0.2;
  p2.x = tx; p2.y = ty; p2.z = 0.2;
  m.points.push_back(p1); m.points.push_back(p2);
  m.scale.x = 0.05; m.scale.y = 0.1; m.scale.z = 0.1;
  m.color.g = 1.0; m.color.a = 1.0;
  ma.markers.push_back(m);
  this->marker_pub_->publish(ma);
}

} // namespace nav2_behaviors

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_behaviors::BackUpTwzFree, nav2_core::Behavior)