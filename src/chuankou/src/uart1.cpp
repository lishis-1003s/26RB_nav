#include "rclcpp/rclcpp.hpp"  
#include <functional>
#include <memory>
#include <string>
#include "serial/serial.h"
#include "geometry_msgs/msg/twist.hpp"  
#include "std_msgs/msg/float32.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
using std::placeholders::_1;

uint8_t tx_buf[32], rx_buf[32];  

struct VelocityData {
    union {
        float f;
        unsigned char uc[4];
    } car_vx;
    union {
        float f;
        unsigned char uc[4];
    } car_vy;
    union {
        float f;
        unsigned char uc[4];
    } car_vw;// 存储yaw，不是角速度
} goal_velocity;

serial::Serial ros_ser;

class MinimalSerialNode : public rclcpp::Node {
public:
    MinimalSerialNode() : Node("minimal_serial_node") {
        sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                goal_velocity.car_vx.f = (msg->linear.x)*2.0;
                goal_velocity.car_vy.f = (msg->linear.y)*2.0;
                //goal_velocity.car_vw.f = msg->angular.z;
            });

        sub_yaw_ = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(
            "/fast_lio/lidar_rotation", 10,
            [this](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
              
                // 存储到 car_vw
                goal_velocity.car_vw.f =  msg->vector.z;
                
                //RCLCPP_DEBUG(this->get_logger(), 
                    //"yaw: %.2f°", msg->vector.z);
            });

        running_pub_ = this->create_publisher<std_msgs::msg::Float32>("/running", 10);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1),
            [this]() { 
                send_velocity();
                receive_navigation();
            });
    }

private:
    void send_velocity() {
        if (!ros_ser.isOpen()) return;

      goal_velocity.car_vx.f = -1.0;
       // goal_velocity.car_vy.f = 1.2;

        memcpy(tx_buf, goal_velocity.car_vx.uc, 4);
        memcpy(tx_buf + 4, goal_velocity.car_vy.uc, 4);
        memcpy(tx_buf + 8, goal_velocity.car_vw.uc, 4);
        ros_ser.write(tx_buf, 12);
        // RCLCPP_INFO(rclcpp::get_logger("velocity_node"),
        //         "yaw=%.2f",
        //         goal_velocity.car_vw.f);
    }

    void receive_navigation() {
        if (!ros_ser.isOpen() || ros_ser.available() < 1) return;

        size_t bytes_read = ros_ser.read(rx_buf, 1);
        if (bytes_read == 1) {
            // 单字节转浮点数
            uint8_t command = rx_buf[0];
            float command_float = static_cast<float>(command);
            
            std_msgs::msg::Float32 msg;
            msg.data = command_float;
            running_pub_->publish(msg);
            
           RCLCPP_INFO(this->get_logger(), "收到指令: %d", command);
        }
    }

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr sub_yaw_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr running_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    ros_ser.setPort("/dev/ttyACM0");
    ros_ser.setBaudrate(460800);
    serial::Timeout timeout = serial::Timeout::simpleTimeout(1000);
    ros_ser.setTimeout(timeout);
    
    try {
        ros_ser.open();
        if (ros_ser.isOpen()) {
            std::cout << "successful" << std::endl;
        }
    } catch (const std::exception& e) {
        return -1;
    }

    rclcpp::spin(std::make_shared<MinimalSerialNode>());
    
    if (ros_ser.isOpen()) {
        ros_ser.close();
    }
    
    rclcpp::shutdown();
    return 0;
}