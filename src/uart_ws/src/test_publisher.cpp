#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "serial/serial.h"

class MockMCUNode : public rclcpp::Node {
public:
    MockMCUNode() : Node("mock_mcu_node") {
        this->declare_parameter("port", "/dev/pts/2");
        this->declare_parameter("baudrate", 460800);

        try {
            ser_.setPort(this->get_parameter("port").as_string());
            ser_.setBaudrate(this->get_parameter("baudrate").as_int());
            auto timeout = serial::Timeout::simpleTimeout(10);
            ser_.setTimeout(timeout);
            ser_.open();
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "无法打开虚拟串口: %s", e.what());
        }

        // 1000Hz
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1), std::bind(&MockMCUNode::send_mock_data, this));
        
        RCLCPP_INFO(this->get_logger(), "模拟单片机已启动，频率: 1000Hz");
    }

private:
    void send_mock_data() {
        if (!ser_.isOpen()) return;

        uint8_t tx_buf[21];
        float fake_yaw = -200.77f;

        // 
        tx_buf[0] = 5;    // Decision_Flag (应 <= 10)
        tx_buf[1] = 7;    // Robot_ID
        tx_buf[2] = 1;    // Outpost_Flag
        
        // 进度 (大端: 0x0004 = 4)
        uint16_t progress = 4;
        tx_buf[3] = (progress >> 8) & 0xFF;
        tx_buf[4] = progress & 0xFF;

        // 剩余弹药 (大端: 0x015E = 350)
        uint16_t bullets = 350;
        tx_buf[5] = (bullets >> 8) & 0xFF;
        tx_buf[6] = bullets & 0xFF;

        // 剩余时间 (大端: 0x01A4 = 420, 应 <= 600)
        uint16_t remain_time = 420;
        tx_buf[7] = (remain_time >> 8) & 0xFF;
        tx_buf[8] = remain_time & 0xFF;

        // HP 数据 (同样大端)
        uint16_t blue_outpost = 1500;
        tx_buf[9]  = (blue_outpost >> 8) & 0xFF;
        tx_buf[10] = blue_outpost & 0xFF;

        uint16_t red_outpost = 1450;
        tx_buf[11] = (red_outpost >> 8) & 0xFF;
        tx_buf[12] = red_outpost & 0xFF;

        uint16_t blue_base = 5000;
        tx_buf[13] = (blue_base >> 8) & 0xFF;
        tx_buf[14] = blue_base & 0xFF;

        uint16_t red_base = 4800;
        tx_buf[15] = (red_base >> 8) & 0xFF;
        tx_buf[16] = red_base & 0xFF;

        // 小 YAW
        memcpy(&tx_buf[17], &fake_yaw, 4);

        ser_.write(tx_buf, 21);
    }

    serial::Serial ser_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MockMCUNode>());
    rclcpp::shutdown();
    return 0;
}