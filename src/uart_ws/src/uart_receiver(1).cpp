#include <mutex>
#include <chrono>
#include <vector>
#include <string>
#include <memory>
#include <functional>
#include <iomanip>
#include <cmath>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/utils.h>
#include "rclcpp/rclcpp.hpp"
#include "serial/serial.h"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/int8.hpp"
#include "rm_interfaces/msg/game_state.hpp"
#include <tf2/convert.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "tf2_ros/transform_broadcaster.h"

using std::placeholders::_1;

class CombinedSerialNode : public rclcpp::Node {
public:
    struct VelocityData {
        union { float f; uint8_t uc[4]; } car_vx;
        union { float f; uint8_t uc[4]; } car_vy;
        union { float f; uint8_t uc[4]; } car_vw;
        uint8_t chassis_type =0;
    };

    union FloatConv {
        float f;
        uint8_t uc[4];
    };

    CombinedSerialNode() : Node("combined_serial_node") {
        this->declare_parameter("port", "/dev/ttyACM1");
        this->declare_parameter("baudrate", 460800);
        this->declare_parameter("score_threshold", 70); 
        this->declare_parameter("debug_mode", true);

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        
        init_serial();
        
        sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                goal_vel_.car_vx.f = static_cast<float>(msg->linear.x) * 2.4f;//
                goal_vel_.car_vy.f = static_cast<float>(msg->linear.y) * 2.4f;//
                // goal_vel_.car_vx.f = static_cast<float>(msg->linear.x) * 3.85f;
                // goal_vel_.car_vy.f = static_cast<float>(msg->linear.y) * 3.85f;
            });

        sub_chassis_type_ = this->create_subscription<std_msgs::msg::Int8>(
            "/chassis_type", 10, [this](const std_msgs::msg::Int8::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                goal_vel_.chassis_type = static_cast<uint8_t>(msg->data);
            });

        game_state_pub_ = this->create_publisher<rm_interfaces::msg::GameState>(
            "/game_state_real", 10);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1), std::bind(&CombinedSerialNode::on_timer, this));
    }

private:
    void init_serial() {
        try {
            ser_.setPort(this->get_parameter("port").as_string());
            ser_.setBaudrate(this->get_parameter("baudrate").as_int());
            auto timeout = serial::Timeout::simpleTimeout(10);
            ser_.setTimeout(timeout);
            ser_.open();
            if (ser_.isOpen()) {
                RCLCPP_INFO(this->get_logger(), "Port Opened: %s", ser_.getPort().c_str());
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Open Failed: %s", e.what());
        }
    }

    void on_timer() {
        if (!ser_.isOpen()) {
            static auto last_retry = this->now();
            if ((this->now() - last_retry).seconds() > 2.0) {
                last_retry = this->now();
                init_serial();
            }
            return;
        }
        update_yaw_from_tf();
        send_velocity();
        receive_game_data();
    }

    void update_yaw_from_tf() {
        try {
            auto transform = tf_buffer_->lookupTransform("odom", "livox_frame", rclcpp::Time(0));
            double yaw_rad = tf2::getYaw(transform.transform.rotation);
            double yaw_deg = yaw_rad * 180.0 / M_PI;

            std::lock_guard<std::mutex> lock(data_mutex_);
            goal_vel_.car_vw.f = static_cast<float>(yaw_deg);
        } catch (const tf2::TransformException & ex) {}
    }

    void send_velocity() {
        uint8_t tx_buf[13];
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            //goal_vel_.car_vx.f = -1.0;
       // goal_velocity.car_vy.f = 1.2;
            memcpy(tx_buf,     goal_vel_.car_vx.uc, 4);
            memcpy(tx_buf + 4, goal_vel_.car_vy.uc, 4);
            memcpy(tx_buf + 8, goal_vel_.car_vw.uc, 4); 
            tx_buf[12] = goal_vel_.chassis_type;
            // RCLCPP_INFO(rclcpp::get_logger("velocity_node"),
            //     "yaw=%.2f",
            //     goal_vel_.car_vx.f);
        }
        ser_.write(tx_buf, 15); //13？
    }

    void receive_game_data() {
        if (ser_.available() < 1) return;

        std::vector<uint8_t> new_data;
        ser_.read(new_data, ser_.available());
        rx_buffer_.insert(rx_buffer_.end(), new_data.begin(), new_data.end());

        const size_t PACKET_LEN = 13; 

        while (rx_buffer_.size() >= PACKET_LEN) {
            int best_index = -1;
            int max_score = 0;

            for (size_t i = 0; i <= rx_buffer_.size() - PACKET_LEN; ++i) {
                int score = calculate_score(rx_buffer_.data() + i);
                if (score > max_score) {
                    max_score = score;
                    best_index = i;
                    if (score >= 100) break;
                }
            }

            int threshold = this->get_parameter("score_threshold").as_int();
            
            if (best_index >= 0 && max_score >= threshold) {
                parse_and_publish(rx_buffer_.data() + best_index);
                rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + best_index + PACKET_LEN);
            } else {
                if (rx_buffer_.size() > 105) {
                    RCLCPP_WARN(this->get_logger(), "Buffer Mismatch, Clearing. Size: %zu", rx_buffer_.size());
                    rx_buffer_.clear();
                }
                break; 
            }
        }
    }

    int calculate_score(const uint8_t* d) {
        int s = 0;
        if(d[0] == 0x66 && d[14] == 0xAA){s+=100;}
        
    //     if (d[0] <= 10) s += 30; // 决策位校验
    //     if (d[1] > 0 && d[1] < 200) s += 20; // ID合理性
        
    //     uint16_t r_time = (d[7] << 8) | d[8];
    //     if (r_time <= 600) s += 50; // 时间戳字段校验
    // //    if (d[0] + d[1] +((d[3] << 8) | d[4]) +((d[5] << 8) | d[4]) +((d[7] << 8) | d[4] == 0 )) s -= 100; 
        return s;
    }

    void parse_and_publish(const uint8_t* d) {
        auto msg = rm_interfaces::msg::GameState();
        auto now_time = this->now();
        msg.header.stamp = now_time;
        msg.header.frame_id = "base_link";

        msg.decision_flag          = d[1];                       // d[0]
        msg.robot_id               = d[2];                       // d[1]
        msg.center_boost_status    = d[3];                       // d[2] (中心增益点)
        msg.current_hp             = (d[4] << 8) | d[5]; // d[3:4]血量
        msg.game_progress          = (d[6] << 8) | d[7]; // d[5:6]比赛状态
        msg.stage_remain_time      = (d[8] << 8) | d[9];

        FloatConv small_yaw;
        memcpy(small_yaw.uc, d + 10, 4);
        double raw_deg = static_cast<double>(small_yaw.f);
        
        double yaw_rad = std::atan2(std::sin(raw_deg * M_PI / 180.0), 
                                    std::cos(raw_deg * M_PI / 180.0));
        double final_deg = yaw_rad * 180.0 / M_PI;

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = now_time;
        t.header.frame_id = "base_link";
        t.child_frame_id = "gimbal_link";
        t.transform.translation.z = 0.10; 

        tf2::Quaternion q;
        q.setRPY(0, 0, -yaw_rad); 
        t.transform.rotation = tf2::toMsg(q);

        tf_broadcaster_->sendTransform(t);
        game_state_pub_->publish(msg);

        //if (this->get_parameter("debug_mode").as_bool()) {
            // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
            //     "[Serial Rx] ID:%d | HP:%d | Time:%ds | Yaw:%.2f deg",
            //     msg.robot_id, msg.current_hp, msg.stage_remain_time, raw_deg);
            
               
       // }
    }

    serial::Serial ser_;
    std::mutex data_mutex_;
    VelocityData goal_vel_;
    std::vector<uint8_t> rx_buffer_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr sub_chassis_type_;
    rclcpp::Publisher<rm_interfaces::msg::GameState>::SharedPtr game_state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CombinedSerialNode>());
    rclcpp::shutdown();
    return 0;
}