#ifndef RM_DECISION_Topics2Blackboard_HPP_
#define RM_DECISION_Topics2Blackboard_HPP_

#include "behaviortree_cpp/bt_factory.h"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>

#include "tf2/convert.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/exceptions.h"

#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp> // 替换原来的 Target 接口
#include "rm_interfaces/msg/auto_aim_target.hpp" // 替换 String 头文件
#include <std_msgs/msg/bool.hpp>

#include "rm_interfaces/msg/game_state.hpp"
#include "rm_decision_cpp/custume_types.hpp"

#include <memory>
#include <optional>
#include <string>

using namespace BT;
namespace rm_decision
{
  class Topics2Blackboard : public SyncActionNode
  {
  public:
    Topics2Blackboard(const std::string &name, const NodeConfig &config, 
                      std::shared_ptr<rclcpp::Node> node, 
                      std::shared_ptr<tf2_ros::Buffer> tf_buffer, 
                      std::shared_ptr<tf2_ros::TransformListener> tf_listener);
    
    ~Topics2Blackboard() override = default;
    NodeStatus tick() override;
    static PortsList providedPorts();

  private:
    rclcpp::Node::SharedPtr node_;

    // 订阅者
    rclcpp::Subscription<rm_interfaces::msg::GameState>::SharedPtr game_state_sub_;
    rclcpp::Subscription<rm_interfaces::msg::AutoAimTarget>::SharedPtr target_sub_; // 修改为 String
      rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr danger_zone_pub_;
    // 回调函数
    void game_state_callback_(const rm_interfaces::msg::GameState::SharedPtr msg);
    void target_callback_(const rm_interfaces::msg::AutoAimTarget::SharedPtr msg); // 修改参数类型

    void check_subscriber_();

    // 内部状态存储
    std::optional<rm_interfaces::msg::GameState> game_state_;
    bool target_received_ = false; // 取代原来的 std::optional<Target>

    geometry_msgs::msg::PoseStamped target_pose_;
    std::string target_armor_id_;
    uint8_t target_armor_id_num_{0};

    // TF 相关
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::string to_frame_;
    double tracking_timeout_s_;
    rclcpp::Time last_tracking_time_;
  };
} // end namespace rm_decision
#endif