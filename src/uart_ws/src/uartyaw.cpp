#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

class TargetTransformer : public rclcpp::Node {
public:
    TargetTransformer() : Node("target_transformer_node") {
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        string_sub_ = this->create_subscription<std_msgs::msg::String>(
            "auto_aim_target_pos", 10,std::bind(&TargetTransformer::on_string_received, this, std::placeholders::_1));
            //sub string x y z id
            pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/tracker/target", 10);
            //pub PoseStamped
        RCLCPP_INFO(this->get_logger(), "Node has started.");
    }

private:
    void on_string_received(const std_msgs::msg::String::SharedPtr msg) {
        double x, y, z, id;
        if (std::sscanf(msg->data.c_str(), "%lf,%lf,%lf,%lf", &x, &y, &z, &id) == 4) {
            geometry_msgs::msg::PoseStamped camera_pose;
            camera_pose.header.stamp = this->now();
            camera_pose.header.frame_id = "gimbal_link"; 
            camera_pose.pose.position.x = x;
            camera_pose.pose.position.y = y;
            camera_pose.pose.position.z = 0;
            camera_pose.pose.orientation.w = 1.0; 

            try {
                auto map_pose = tf_buffer_->transform(camera_pose, "map");
                pose_pub_->publish(map_pose);

            } catch (tf2::TransformException &ex) {
               // RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(),1000, "Waiting for TF: %s", ex.what());
            }
        }
    }
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr string_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};
int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TargetTransformer>());
    rclcpp::shutdown();
    return 0;
}