#include "behaviortree_cpp/bt_factory.h"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

namespace rm_decision {
class TargetPredictor : public BT::SyncActionNode {
public:
    TargetPredictor(const std::string& name, const BT::NodeConfig& config, std::shared_ptr<rclcpp::Node> node)
        : SyncActionNode(name, config), node_(node) {
        node_->get_parameter_or("predict_time", predict_time_, 0.4);
        node_->get_parameter_or("ema_alpha", ema_alpha_, 0.2);
        node_->get_parameter_or("v_deadband", v_deadband_, 0.2);
        node_->get_parameter_or("v_max", v_max_, 6.0);
    }

    static BT::PortsList providedPorts() {
        return { BT::InputPort<geometry_msgs::msg::PoseStamped>("target_position"),
                 BT::OutputPort<geometry_msgs::msg::PoseStamped>("predicted_target") };
    }

    BT::NodeStatus tick() override {
        auto msg = getInput<geometry_msgs::msg::PoseStamped>("target_position");
        if (!msg) return BT::NodeStatus::FAILURE;

        auto current_pose = msg.value();
        if (last_pose_.header.stamp.nanosec != 0) {
            double dt = (rclcpp::Time(current_pose.header.stamp) - rclcpp::Time(last_pose_.header.stamp)).seconds();
            if (dt > 0.005 && dt < 0.5) {
                double vx = (current_pose.pose.position.x - last_pose_.pose.position.x) / dt;
                double vy = (current_pose.pose.position.y - last_pose_.pose.position.y) / dt;
                
                v_f_x_ = (1.0 - ema_alpha_) * v_f_x_ + ema_alpha_ * vx;
                v_f_y_ = (1.0 - ema_alpha_) * v_f_y_ + ema_alpha_ * vy;

                double v_mag = std::hypot(v_f_x_, v_f_y_);
                if (v_mag < v_deadband_) { v_f_x_ = 0; v_f_y_ = 0; }
                else if (v_mag > v_max_) { v_f_x_ *= (v_max_/v_mag); v_f_y_ *= (v_max_/v_mag); }

                current_pose.pose.position.x += v_f_x_ * predict_time_;
                current_pose.pose.position.y += v_f_y_ * predict_time_;
            }
        }
        last_pose_ = msg.value();
        setOutput("predicted_target", current_pose);
        return BT::NodeStatus::SUCCESS;
    }
private:
    std::shared_ptr<rclcpp::Node> node_;
    geometry_msgs::msg::PoseStamped last_pose_;
    double v_f_x_ = 0, v_f_y_ = 0;
    double predict_time_, ema_alpha_, v_deadband_, v_max_;
};
}