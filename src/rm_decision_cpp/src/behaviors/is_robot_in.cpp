#include "rm_decision_cpp/behaviors/is_robot_in.hpp"
#include <algorithm>

namespace rm_decision
{

IsRobotIn::IsRobotIn(const std::string& name,
                     const BT::NodeConfig& config,
                     std::shared_ptr<rclcpp::Node> node,
                     std::shared_ptr<tf2_ros::Buffer> tf_buffer,
                     std::shared_ptr<tf2_ros::TransformListener> tf_listener)
: BT::DecoratorNode(name, config),
  node_(node),
  tf_buffer_(tf_buffer),
  tf_listener_(tf_listener)
{
  node_->get_parameter_or<std::string>("global_frame", global_frame_, "map");
  node_->get_parameter_or<std::string>("base_frame", base_frame_, "base_link");

  marker_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
      "zone_marker", 10);

  loadZonesFromParameters();

  for (const auto& [zone_name, pts] : zones_map_) {
    publishVisualization(zone_name, pts, false);
  }
}

void IsRobotIn::loadZonesFromParameters()
{
  auto overrides = node_->get_node_parameters_interface()->get_parameter_overrides();

  for (const auto& pair : overrides) {
    const std::string& name = pair.first;

    if (name.rfind("zones.", 0) != 0)
      continue;

    try {
      std::vector<double> coords;

      if (pair.second.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
        coords = pair.second.get<std::vector<double>>();
      } else if (pair.second.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
        auto int_coords = pair.second.get<std::vector<int64_t>>();
        for (auto i : int_coords)
          coords.push_back(static_cast<double>(i));
      }

      if (coords.empty())
        continue;

      std::vector<geometry_msgs::msg::Point> pts;
      for (size_t i = 0; i + 1 < coords.size(); i += 2) {
        geometry_msgs::msg::Point p;
        p.x = coords[i];
        p.y = coords[i + 1];
        p.z = 0.15;
        pts.push_back(p);
      }

      std::string zone_key = name.substr(name.find_last_of('.') + 1);
      zones_map_[zone_key] = pts;

      RCLCPP_INFO(node_->get_logger(),
                  "Loaded zone: %s (points: %zu)",
                  zone_key.c_str(), pts.size());
    } catch (const std::exception& e) {
      RCLCPP_WARN(node_->get_logger(),
                  "Failed to parse zone %s: %s",
                  name.c_str(), e.what());
    }
  }
}

BT::NodeStatus IsRobotIn::tick()
{
  std::string zone_name;
  if (!getInput("zone_name", zone_name))
    return BT::NodeStatus::FAILURE;

  auto it = zones_map_.find(zone_name);
  if (it == zones_map_.end()) {
    RCLCPP_ERROR_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "Zone '%s' not found!", zone_name.c_str());
    return BT::NodeStatus::FAILURE;
  }

  geometry_msgs::msg::PoseStamped check_pose;
  if (!nav2_util::getCurrentPose(check_pose, *tf_buffer_,
                                global_frame_, base_frame_, 0.1)) {
    return BT::NodeStatus::FAILURE;
  }

  const auto& vertices = it->second;
  bool is_inside = isPointInPolygon(check_pose.pose.position, vertices);

  publishVisualization(zone_name, vertices, is_inside);

  if (is_inside) {
    config().blackboard->set("zone_detection_time", node_->now());
    return child_node_ ? child_node_->executeTick()
                      : BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::FAILURE;
}

bool IsRobotIn::isPointInPolygon(const geometry_msgs::msg::Point& p,
                                 const std::vector<geometry_msgs::msg::Point>& poly)
{
  bool inside = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    if (((poly[i].y > p.y) != (poly[j].y > p.y)) &&
        (p.x < (poly[j].x - poly[i].x) * (p.y - poly[i].y) /
                    (poly[j].y - poly[i].y) +
                    poly[i].x)) {
      inside = !inside;
    }
  }
  return inside;
}

void IsRobotIn::publishVisualization(const std::string& zone_name,
                                    const std::vector<geometry_msgs::msg::Point>& vertices,
                                    bool is_inside)
{
  auto now = node_->now();

  visualization_msgs::msg::Marker border;
  border.header.frame_id = global_frame_;
  border.header.stamp = now;
  border.ns = "border_" + zone_name;
  border.id = 0;
  border.type = visualization_msgs::msg::Marker::LINE_STRIP;
  border.action = visualization_msgs::msg::Marker::ADD;
  border.scale.x = 0.05;
  border.color.a = 0.8;
  border.color.r = 1.0;
  border.color.g = 1.0;
  border.color.b = 0.0;

  for (const auto& pt : vertices)
    border.points.push_back(pt);
  if (!vertices.empty())
    border.points.push_back(vertices.front());

  marker_pub_->publish(border);

  visualization_msgs::msg::Marker mist;
  mist.header = border.header;
  mist.ns = "mist_" + zone_name;
  mist.id = 1;
  mist.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;

  if (is_inside && vertices.size() >= 3) {
    mist.action = visualization_msgs::msg::Marker::ADD;
    mist.scale.x = 1.0;
    mist.scale.y = 1.0;
    mist.scale.z = 1.0;
    mist.color.a = 0.4;
    mist.color.r = 0.0;
    mist.color.g = 0.7;
    mist.color.b = 1.0;

    geometry_msgs::msg::Point center;
    for (const auto& v : vertices) {
      center.x += v.x;
      center.y += v.y;
    }
    center.x /= vertices.size();
    center.y /= vertices.size();
    center.z = 0.05;

    for (size_t i = 0; i < vertices.size(); ++i) {
      mist.points.push_back(center);
      mist.points.push_back(vertices[i]);
      mist.points.push_back(vertices[(i + 1) % vertices.size()]);
    }

    marker_pub_->publish(mist);
  } else {
    mist.action = visualization_msgs::msg::Marker::DELETE;
    marker_pub_->publish(mist);
  }
}

BT::PortsList IsRobotIn::providedPorts()
{
  return { BT::InputPort<std::string>("zone_name") };
}

} // namespace rm_decision