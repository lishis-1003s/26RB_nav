#include "behaviortree_cpp/bt_factory.h"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace BT;

namespace rm_decision {
class TargetPredictor : public SyncActionNode {
public:
    TargetPredictor(const std::string& name, const NodeConfig& config, std::shared_ptr<rclcpp::Node> node)
        : SyncActionNode(name, config), node_(node) {
        // 参数初始化
        node_->get_parameter_or<double>("predict_time", predict_time_, 0.4); // 预测时长
        node_->get_parameter_or<double>("ema_alpha", ema_alpha_, 0.2);       // 滤波系数
        node_->get_parameter_or<double>("v_deadband", v_deadband_, 0.2);     // 速度死区 (m/s)
        node_->get_parameter_or<double>("v_max", v_max_, 5.0);               // 速度上限
    }

    static PortsList providedPorts() {
        return {
            InputPort<geometry_msgs::msg::PoseStamped>("target_position"),
            OutputPort<geometry_msgs::msg::PoseStamped>("predicted_target")
        };
    }

    NodeStatus tick() override {
        auto msg = getInput<geometry_msgs::msg::PoseStamped>("target_position");
        if (!msg) return NodeStatus::FAILURE;

        auto current_pose = msg.value();
        rclcpp::Time now = current_pose.header.stamp;

        if (last_pose_.header.stamp.nanosec != 0) {
            double dt = (now - rclcpp::Time(last_pose_.header.stamp)).seconds();
            
            if (dt > 0.001 && dt < 0.5) {
                // 1. 计算原始速度
                double vx_raw = (current_pose.pose.position.x - last_pose_.pose.position.x) / dt;
                double vy_raw = (current_pose.pose.position.y - last_pose_.pose.position.y) / dt;

                // 2. EMA 滤波 (V_filtered = 0.8 * V_old + 0.2 * V_new)
                v_f_x_ = (1.0 - ema_alpha_) * v_f_x_ + ema_alpha_ * vx_raw;
                v_f_y_ = (1.0 - ema_alpha_) * v_f_y_ + ema_alpha_ * vy_raw;

                // 3. 死区与限速判定
                double v_mag = std::hypot(v_f_x_, v_f_y_);
                if (v_mag < v_deadband_) {
                    v_f_x_ = 0.0; v_f_y_ = 0.0; // 视为静止，防止原地抖动
                } else if (v_mag > v_max_) {
                    v_f_x_ = (v_f_x_ / v_mag) * v_max_;
                    v_f_y_ = (v_f_y_ / v_mag) * v_max_;
                }

                // 4. 外推位置
                current_pose.pose.position.x += v_f_x_ * predict_time_;
                current_pose.pose.position.y += v_f_y_ * predict_time_;
            }
        }

        last_pose_ = msg.value(); // 核心：记录原始观测值而非预测值
        setOutput("predicted_target", current_pose);
        return NodeStatus::SUCCESS;
    }

private:
    std::shared_ptr<rclcpp::Node> node_;
    geometry_msgs::msg::PoseStamped last_pose_;
    double v_f_x_ = 0.0, v_f_y_ = 0.0;
    double predict_time_, ema_alpha_, v_deadband_, v_max_;
};
}