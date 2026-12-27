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
#include <tf2_ros/transform_broadcaster.h>
using std::placeholders::_1;
class CombinedSerialNode : public rclcpp::Node {
public:
    struct VelocityData {
        union { float f; uint8_t uc[4]; } car_vx;
        union { float f; uint8_t uc[4]; } car_vy;
        union { float f; uint8_t uc[4]; } car_vw;
        uint8_t chassis_type = 0;
    };

    CombinedSerialNode() : Node("combined_serial_node") {
       
        this->declare_parameter("port", "/dev/pts/2");
        this->declare_parameter("baudrate", 460800);
        this->declare_parameter("score_threshold", 60);
        this->declare_parameter("debug_mode", true);

        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        init_serial();
        
        sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
               
                goal_vel_.car_vx.f = static_cast<float>(msg->linear.x * 2.0);
                goal_vel_.car_vy.f = static_cast<float>(msg->linear.y * 2.0);

            });

        //
        sub_chassis_type_ = this->create_subscription<std_msgs::msg::Int8>(
            "/chassis_type", 10, [this](const std_msgs::msg::Int8::SharedPtr msg) {
                std::lock_guard<std::mutex> lock(data_mutex_);
                goal_vel_.chassis_type = static_cast<uint8_t>(msg->data);
            });

        //
        game_state_pub_ = this->create_publisher<rm_interfaces::msg::GameState>(
            "/game_state_real", 10);

        // 
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1), std::bind(&CombinedSerialNode::on_timer, this));

        //RCLCPP_INFO(this->get_logger(), "Combined Serial Node started, listening to TF: odom -> livox_frame");
    }

private:
    // 
    void update_yaw_from_tf() {
        try {
            auto transform = tf_buffer_->lookupTransform("odom", "livox_frame", rclcpp::Time(0)); //
            double yaw_rad = tf2::getYaw(transform.transform.rotation);
            double yaw_deg = yaw_rad * 180.0 / M_PI;

            std::lock_guard<std::mutex> lock(data_mutex_);
            goal_vel_.car_vw.f = static_cast<float>(yaw_deg);

        } catch (const tf2::TransformException & ex) {

            static bool warned = false;
            if (!warned) {
                RCLCPP_WARN(this->get_logger(), "Waiting for TF odom -> livox_frame...");
                warned = true;
            }
        }
    }

    void init_serial() {
        try {
            ser_.setPort(this->get_parameter("port").as_string());
            ser_.setBaudrate(this->get_parameter("baudrate").as_int());
            auto timeout = serial::Timeout::simpleTimeout(10);
            ser_.setTimeout(timeout);
            ser_.open();
            if (ser_.isOpen()) {
                RCLCPP_INFO(this->get_logger(), "Serial port opened: %s", ser_.getPort().c_str());
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", e.what());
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
    // {
    //     std::lock_guard<std::mutex> lock(data_mutex_);
    //     goal_vel_.car_vx.f = 1.0f;        // 
    //    // goal_vel_.car_vy.f = 0.5f;        // 
    //    // goal_vel_.car_vw.f = 0.0f;        // 
    //    // goal_vel_.chassis_type = 1;     
    // }

        update_yaw_from_tf();
        send_velocity();
        receive_game_data();
    }

    void send_velocity() {
        uint8_t tx_buf[13];
        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            memcpy(tx_buf,     goal_vel_.car_vx.uc, 4);
            memcpy(tx_buf + 4, goal_vel_.car_vy.uc, 4);
            memcpy(tx_buf + 8, goal_vel_.car_vw.uc, 4); 
            tx_buf[12] = goal_vel_.chassis_type;
        }
        ser_.write(tx_buf, 13);
    }

    void receive_game_data() {
        if (ser_.available() < 1) return;

        std::vector<uint8_t> new_data;
        ser_.read(new_data, ser_.available());
        rx_buffer_.insert(rx_buffer_.end(), new_data.begin(), new_data.end());

        if (rx_buffer_.size() > 500) {
            rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.end() - 100);
        }

        while (rx_buffer_.size() >= 19) {
            int best_index = -1;
            int max_score = 0;

            for (size_t i = 0; i <= rx_buffer_.size() - 19; ++i) {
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
                rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + best_index + 19);
            } else {
                break;
            }
        }
    }

    int calculate_score(const uint8_t* d) {
        int s = 0;
        if (d[0] <= 4) s += 40;
        uint16_t progress = (d[5] << 8) | d[6];
        if (progress <= 10) s += 30;
        uint16_t r_time = (d[7] << 8) | d[8];
        if (r_time <= 600) s += 30;
        return s;
    }

    void parse_and_publish(const uint8_t* d) {
        auto msg = rm_interfaces::msg::GameState();
        msg.header.stamp = this->now();
        msg.header.frame_id = "serial_link";

         msg.decision_flag          = d[0];                       // d[0]
        msg.robot_id               = d[1];                       // d[1]
        msg.center_boost_status    = d[2];                       // d[2] (中心增益点)
        msg.current_hp             = ((d[3] << 8) | d[4]); // d[3:4]血量
        msg.game_progress          = ((d[5] << 8) | d[6]); // d[5:6]比赛状态
        msg.stage_remain_time      = ((d[7] << 8) | d[8]); // d[7:8]比赛时间倒计时制


        if (this->get_parameter("debug_mode").as_bool()) {
            static int debug_cnt = 0;
            if (debug_cnt++ % 100 == 0) {
                RCLCPP_INFO(this->get_logger(), "Current Yaw (deg): %.2f", goal_vel_.car_vw.f);
            }
        }

        game_state_pub_->publish(msg);
    }
    serial::Serial ser_;
    std::mutex data_mutex_;
    VelocityData goal_vel_;
    std::vector<uint8_t> rx_buffer_;
    // TF
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr sub_chassis_type_;
    rclcpp::Publisher<rm_interfaces::msg::GameState>::SharedPtr game_state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<CombinedSerialNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}


// #include <mutex>
// #include <chrono>
// #include <vector>
// #include <string>
// #include <memory>
// #include <functional>
// #include <iomanip>
// #include <cmath>
// #include <tf2_ros/transform_listener.h>
// #include <tf2_ros/buffer.h>
// #include <tf2/utils.h>
// #include "rclcpp/rclcpp.hpp"
// #include "serial/serial.h"
// #include "geometry_msgs/msg/twist.hpp"
// #include "std_msgs/msg/int8.hpp"
// #include "rm_interfaces/msg/game_state.hpp"
// using std::placeholders::_1;

// /************************************************* CRC ***************************************************************/  
// const uint16_t crctab16[] =   
// {  
//     0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,

//     0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,

//     0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,

//     0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,

//     0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,

//     0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,

//     0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,

//     0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,

//     0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,

//     0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,

//     0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,

//     0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,

//     0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,

//     0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,

//     0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,

//     0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,

//     0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,

//     0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,

//     0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,

//     0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,

//     0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,

//     0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,

//     0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,

//     0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,

//     0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,

//     0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,

//     0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,

//     0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,

//     0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,

//     0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,

//     0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,

//     0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78,

// };  
// class CombinedSerialNode : public rclcpp::Node {
// public:
//     struct VelocityData {
//         union { float f; uint8_t uc[4]; } car_vx;
//         union { float f; uint8_t uc[4]; } car_vy;
//         union { float f; uint8_t uc[4]; } car_vw;
//         uint8_t chassis_type = 0;
//     };

//     CombinedSerialNode() : Node("combined_serial_node") {
       
//         this->declare_parameter("port", "/dev/pts/2");
//         this->declare_parameter("baudrate", 460800);
//         this->declare_parameter("score_threshold", 60);
//         this->declare_parameter("debug_mode", true);

//         tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
//         tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
//         init_serial();
        
//         sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
//             "/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
//                 std::lock_guard<std::mutex> lock(data_mutex_);
               
//                 goal_vel_.car_vx.f = static_cast<float>(msg->linear.x * 2.0);
//                 goal_vel_.car_vy.f = static_cast<float>(msg->linear.y * 2.0);

//             });

//         //
//         sub_chassis_type_ = this->create_subscription<std_msgs::msg::Int8>(
//             "/chassis_type", 10, [this](const std_msgs::msg::Int8::SharedPtr msg) {
//                 std::lock_guard<std::mutex> lock(data_mutex_);
//                 goal_vel_.chassis_type = static_cast<uint8_t>(msg->data);
//             });

//         //
//         game_state_pub_ = this->create_publisher<rm_interfaces::msg::GameState>(
//             "/game_state_real", 10);

//         // 
//         timer_ = this->create_wall_timer(
//             std::chrono::milliseconds(1), std::bind(&CombinedSerialNode::on_timer, this));

//         //RCLCPP_INFO(this->get_logger(), "Combined Serial Node started, listening to TF: odom -> livox_frame");
//     }

// private:
// //CRC16 计算函数
//     uint16_t get_crc16(const uint8_t* p_data, uint32_t len) {
//         uint16_t fcs = 0xffff;
//         while (len--) {
//             fcs = (fcs >> 8) ^ crctab16[(fcs ^ *p_data++) & 0xff];
//         }
//         return ~fcs; // 取反
//     }
    
//     void update_yaw_from_tf() {
//         try {
//             auto transform = tf_buffer_->lookupTransform("odom", "livox_frame", rclcpp::Time(0)); //
//             double yaw_rad = tf2::getYaw(transform.transform.rotation);
//             double yaw_deg = yaw_rad * 180.0 / M_PI;

//             std::lock_guard<std::mutex> lock(data_mutex_);
//             goal_vel_.car_vw.f = static_cast<float>(yaw_deg);

//         } catch (const tf2::TransformException & ex) {

//             static bool warned = false;
//             if (!warned) {
//                 RCLCPP_WARN(this->get_logger(), "Waiting for TF odom -> livox_frame...");
//                 warned = true;
//             }
//         }
//     }

//     void init_serial() {
//         try {
//             ser_.setPort(this->get_parameter("port").as_string());
//             ser_.setBaudrate(this->get_parameter("baudrate").as_int());
//             auto timeout = serial::Timeout::simpleTimeout(10);
//             ser_.setTimeout(timeout);
//             ser_.open();
//             if (ser_.isOpen()) {
//                 RCLCPP_INFO(this->get_logger(), "Serial port opened: %s", ser_.getPort().c_str());
//             }
//         } catch (const std::exception& e) {
//             RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", e.what());
//         }
//     }

//     void on_timer() {
//         if (!ser_.isOpen()) {
//             static auto last_retry = this->now();
//             if ((this->now() - last_retry).seconds() > 2.0) {
//                 last_retry = this->now();
//                 init_serial();
//             }
//             return;
//         }
//     // {
//     //     std::lock_guard<std::mutex> lock(data_mutex_);
//     //     goal_vel_.car_vx.f = 1.0f;        // 
//     //    // goal_vel_.car_vy.f = 0.5f;        // 
//     //    // goal_vel_.car_vw.f = 0.0f;        // 
//     //    // goal_vel_.chassis_type = 1;     
//     // }

//         update_yaw_from_tf();
//         send_velocity();
//         receive_game_data();
//     }

//     void send_velocity() {
//         uint8_t tx_buf[15];
//         {
//             std::lock_guard<std::mutex> lock(data_mutex_);
//             memcpy(tx_buf,     goal_vel_.car_vx.uc, 4);
//             memcpy(tx_buf + 4, goal_vel_.car_vy.uc, 4);
//             memcpy(tx_buf + 8, goal_vel_.car_vw.uc, 4); 
//             tx_buf[12] = goal_vel_.chassis_type;
//         }
//         计算并添加 CRC
//         uint16_t crc_val = get_crc16(tx_buf, 13);
//         tx_buf[13] = (uint8_t)(crc_val & 0xff);
//         tx_buf[14] = (uint8_t)((crc_val >> 8) & 0xff);

//         ser_.write(tx_buf, 15);
//         // RCLCPP_INFO(rclcpp::get_logger("velocity_node"),
//         //         "yaw=%.2f",
//         //         goal_velocity.car_vw.f);
//     }

//     void receive_game_data() {
//         if (ser_.available() < 1) return;

//         std::vector<uint8_t> new_data;
//         ser_.read(new_data, ser_.available());
//         rx_buffer_.insert(rx_buffer_.end(), new_data.begin(), new_data.end());

//         if (rx_buffer_.size() > 500) {
//             rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.end() - 100);
//         }

//         while (rx_buffer_.size() >= 19) {
//             int best_index = -1;
//             int max_score = 0;

//             for (size_t i = 0; i <= rx_buffer_.size() - 19; ++i) {
//                 int score = calculate_score(rx_buffer_.data() + i);
//                 if (score > max_score) {
//                     max_score = score;
//                     best_index = i;
//                     if (score >= 100) break;
//                 }
//             }

//             int threshold = this->get_parameter("score_threshold").as_int();
//             if (best_index >= 0 && max_score >= threshold) {
//                 parse_and_publish(rx_buffer_.data() + best_index);
//                 rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + best_index + 19);
//             } else {
//                 break;
//             }
//         }
//     }

//     int calculate_score(const uint8_t* d) {
//         int s = 0;
//         if (d[0] <= 4) s += 40;
//         uint16_t progress = (d[5] << 8) | d[6];
//         if (progress <= 10) s += 30;
//         uint16_t r_time = (d[7] << 8) | d[8];
//         if (r_time <= 600) s += 30;
//         return s;
//     }

//     void parse_and_publish(const uint8_t* d) {
//         auto msg = rm_interfaces::msg::GameState();
//         msg.header.stamp = this->now();
//         msg.header.frame_id = "serial_link";

//         msg.decision_flag          = d[0];
//         msg.outpost_flag           = (d[1] << 8) | d[2];
//         msg.robot_id               = (d[3] << 8) | d[4];
//         msg.game_progress          = (d[5] << 8) | d[6];
//         msg.stage_remain_time      = (d[7] << 8) | d[8];
//         msg.bullet_remaining_17mm  = (d[9] << 8) | d[10];
//         msg.blue_outpost_hp        = (d[11] << 8) | d[12];
//         msg.outpost_flag         = (d[13] << 8) | d[14];
//         msg.blue_base_hp           = (d[15] << 8) | d[16];
//         msg.red_base_hp            = (d[17] << 8) | d[18];

//         if (this->get_parameter("debug_mode").as_bool()) {
//             static int debug_cnt = 0;
//             if (debug_cnt++ % 100 == 0) {
//                 RCLCPP_INFO(this->get_logger(), "Current Yaw (deg): %.2f", goal_vel_.car_vw.f);
//             }
//         }

//         game_state_pub_->publish(msg);
//     }
//     serial::Serial ser_;
//     std::mutex data_mutex_;
//     VelocityData goal_vel_;
//     std::vector<uint8_t> rx_buffer_;
//     // TF
//     std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
//     std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

//     rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
//     rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr sub_chassis_type_;
//     rclcpp::Publisher<rm_interfaces::msg::GameState>::SharedPtr game_state_pub_;
//     rclcpp::TimerBase::SharedPtr timer_;
// };

// int main(int argc, char** argv) {
//     rclcpp::init(argc, argv);
//     auto node = std::make_shared<CombinedSerialNode>();
//     rclcpp::spin(node);
//     rclcpp::shutdown();
//     return 0;
// }