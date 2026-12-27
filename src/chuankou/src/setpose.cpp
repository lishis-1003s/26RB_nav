#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

class MapToOdomTfNode : public rclcpp::Node
{
public:
  MapToOdomTfNode()
  : Node("map_to_odom_tf_node"),
    map_frame_id_("map"),
    odom_frame_id_("odom")
  {
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

    sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      std::bind(&MapToOdomTfNode::onInitialPose, this, std::placeholders::_1));

    timer_ = this->create_wall_timer( //
      std::chrono::milliseconds(100),
      [this]() {
        this->publishTransform();
      });

    sendIdentityTransform();

    RCLCPP_INFO(get_logger(), "Waiting for /initialpose to update map->odom ...");
  }

private:

  void sendIdentityTransform()
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp            = now();
    t.header.frame_id         = map_frame_id_;
    t.child_frame_id          = odom_frame_id_;
    t.transform.translation.x = 0.0;
    t.transform.translation.y = 0.0;
    t.transform.translation.z = 0.0;
    t.transform.rotation.x    = 0.0;
    t.transform.rotation.y    = 0.0;
    t.transform.rotation.z    = 0.0;
    t.transform.rotation.w    = 1.0;
    tf_broadcaster_->sendTransform(t);
    last_transform_ = t;
  }

  void onInitialPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    //last_transform_.header.stamp          = msg->header.stamp;
    last_transform_.header.frame_id         = map_frame_id_;
    last_transform_.child_frame_id          = odom_frame_id_;
    last_transform_.transform.translation.x = msg->pose.pose.position.x;
    last_transform_.transform.translation.y = msg->pose.pose.position.y;
    last_transform_.transform.translation.z = msg->pose.pose.position.z;
    last_transform_.transform.rotation    = msg->pose.pose.orientation;
  }

  void publishTransform()
  {
    last_transform_.header.stamp = now();  
    tf_broadcaster_->sendTransform(last_transform_);  
  }

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;  
  std::string map_frame_id_;
  std::string odom_frame_id_;
  geometry_msgs::msg::TransformStamped last_transform_; 
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapToOdomTfNode>());
  rclcpp::shutdown();
  return 0;
}