#ifndef BEHAVIOR_EXT_PLUGINS__BACK_UP_TWZ_FREE_ACTION_HPP_
#define BEHAVIOR_EXT_PLUGINS__BACK_UP_TWZ_FREE_ACTION_HPP_

#include <string>
#include <memory>
#include <vector>

#include "nav2_behaviors/timed_behavior.hpp"
#include "nav2_msgs/action/back_up.hpp"  // 必须包含此头文件
#include "nav2_msgs/srv/get_costmap.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_util/node_utils.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace nav2_behaviors
{
// 在 Humble 中，Action 名直接跟在命名空间后
using BackUpAction = nav2_msgs::action::BackUp;

class BackUpTwzFree : public TimedBehavior<BackUpAction>
{
public:
  void onConfigure() override;
  // 注意这里的参数类型修正
  Status onRun(const std::shared_ptr<const BackUpAction::Goal> command) override;
  Status onCycleUpdate() override;

protected:
  void publishMarkers(double tx, double ty);
  
  double robot_radius_;
  double max_radius_;
  double cost_threshold_;
  bool visualization_;
  std::string local_service_name_;
  std::string global_service_name_;

  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr local_costmap_client_;
  rclcpp::Client<nav2_msgs::srv::GetCostmap>::SharedPtr global_costmap_client_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  double twist_x_;
  double twist_y_;
  double command_x_;
  rclcpp::Time end_time_;
  geometry_msgs::msg::PoseStamped initial_pose_;
};
}
#endif