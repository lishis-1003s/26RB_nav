#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <mutex>

class VelocityFilterNode : public rclcpp::Node
{
public:
    VelocityFilterNode() : Node("velocity_filter"), 
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_)
    {
        // 区域参数
        zone_x_min_ = 1.0;
        zone_x_max_ = 3.5;
        zone_y_min_ = -0.1;
        zone_y_max_ = 2.0;
        constant_speed_ = 0.25;
        
        // 订阅Nav2速度
        cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                processVelocityCommand(*msg);
            });
        
        // 发布到新话题
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_out", 10);
        
        // 定时获取机器人位置
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            [this]() { updateRobotPosition(); });
        
        RCLCPP_INFO(this->get_logger(), "速度过滤器启动");
    }

private:
    void updateRobotPosition()
    {
        try {
            geometry_msgs::msg::TransformStamped transform = 
                tf_buffer_.lookupTransform("map", "base_link", tf2::TimePointZero);
            
            std::lock_guard<std::mutex> lock(mutex_);
            
            robot_x_ = transform.transform.translation.x;
            robot_y_ = transform.transform.translation.y;
            
            // 区域检测
            bool was_in_zone = in_special_zone_;
            in_special_zone_ = (robot_x_ >= zone_x_min_ && robot_x_ <= zone_x_max_ &&
                               robot_y_ >= zone_y_min_ && robot_y_ <= zone_y_max_);
            
            // 只在状态变化时输出
            if (was_in_zone != in_special_zone_) {
                if (in_special_zone_) {
                    RCLCPP_INFO(this->get_logger(), "进入锁定区域");
                } else {
                    RCLCPP_INFO(this->get_logger(), "离开锁定区域");
                }
            }
            
        } catch (tf2::TransformException& ex) {
            // 静默处理错误
        }
    }
    
    void processVelocityCommand(const geometry_msgs::msg::Twist& input_cmd)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        
        geometry_msgs::msg::Twist output_cmd = input_cmd;
        
        if (in_special_zone_) {
            // 在区域内应用特殊控制
            if (input_cmd.linear.x < -0.01) {
                // 后退：听Nav2的
                output_cmd.linear.y = 0.0;
                output_cmd.angular.z = 0.0;
            } else {
                // 前进：恒定速度
                output_cmd.linear.x = constant_speed_;
                output_cmd.linear.y = 0.0;
                output_cmd.angular.z = 0.0;
            }
        }
        
        // 发布处理后的速度
        cmd_pub_->publish(output_cmd);
    }
    
    // 区域参数
    double zone_x_min_, zone_x_max_;
    double zone_y_min_, zone_y_max_;
    double constant_speed_;
    
    // 机器人状态
    double robot_x_ = 0.0, robot_y_ = 0.0;
    bool in_special_zone_ = false;
    std::mutex mutex_;
    
    // TF2相关
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    
    // ROS2接口
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<VelocityFilterNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}