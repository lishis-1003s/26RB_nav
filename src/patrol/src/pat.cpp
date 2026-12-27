#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>
#include <cmath>
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

using namespace std::chrono_literals;

class SlalomFinalDecisionNode : public rclcpp::Node {
public:
    using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleSingle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    SlalomFinalDecisionNode() : Node("slalom_decision_node") {
        all_pts_ = {
            {6.60, 0.456, 0.0}, {6.0, 1.74, 0.0}, {2.5, 1.50, 0.0},    // Group 0
            {-0.54, 1.50, 0.0}, {0.00, 2.70, 0.0}, {2.50, 2.50, 0.0},  // Group 1
            {6.60, 2.456, 0.0}, {6.00, 3.74, 0.0}, {2.5, 3.50, 0.0},   // Group 2
            {-0.46, 3.46, 0.0}, {0.00, 4.70, 0.0}, {2.50, 4.80, 0.0},  // Group 3
            {6.0, 5.0, 0.0}                                            // Group 4
        };
        groups_ = {{0, 1, 2}, {3, 4, 5}, {6, 7, 8}, {9, 10,11},{12}};

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        
        action_client_ = rclcpp_action::create_client<NavigateThroughPoses>(this, "navigate_through_poses");
        single_action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

        // RCLCPP_INFO(this->get_logger(), "---------------------------------------");
        // RCLCPP_INFO(this->get_logger(), "1: Go to (0,0) ONLY");
        // RCLCPP_INFO(this->get_logger(), "2: Start Slalom IMMEDIATELY");
        // RCLCPP_INFO(this->get_logger(), "3: Go to (0,0) THEN Start Slalom");
        // RCLCPP_INFO(this->get_logger(), "---------------------------------------");

        input_timer_ = this->create_wall_timer(50ms, std::bind(&SlalomFinalDecisionNode::checkKeyboard, this));
        monitor_timer_ = this->create_wall_timer(50ms, std::bind(&SlalomFinalDecisionNode::monitorProgress, this));
    }

private:
    struct Point { double x, y, yaw; };
    std::vector<Point> all_pts_;
    std::vector<std::vector<int>> groups_;
    size_t current_group_idx_ = 0;
    bool is_switching_ = false;
    bool auto_slalom_active_ = false; 
    bool chain_start_slalom_ = false; // 用于按键3的标志位
    rclcpp::Time last_send_time_{0, 0, RCL_ROS_TIME};

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp_action::Client<NavigateThroughPoses>::SharedPtr action_client_;
    rclcpp_action::Client<NavigateToPose>::SharedPtr single_action_client_;
    rclcpp::TimerBase::SharedPtr input_timer_, monitor_timer_;

    void checkKeyboard() {
        struct timeval tv = {0, 0};
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(STDIN_FILENO, &fds);
        select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv);

        if (FD_ISSET(STDIN_FILENO, &fds)) {
            char c;
            read(STDIN_FILENO, &c, 1);
            if (c == '1') {
                chain_start_slalom_ = false;
                goToZero();
            } else if (c == '2') {
                startSlalom();
            } else if (c == '3') {
                chain_start_slalom_ = true;
                goToZero();
            }
        }
    }

    void goToZero() {
        //RCLCPP_WARN(this->get_logger(), "Command: Moving to (0,0)...");
        auto_slalom_active_ = false;
        action_client_->async_cancel_all_goals();

        auto goal = NavigateToPose::Goal();
        goal.pose.header.frame_id = "map";
        goal.pose.header.stamp = this->now();
        goal.pose.pose.position.x = 0.0;
        goal.pose.pose.position.y = 0.0;
        goal.pose.pose.orientation.w = 1.0;

        auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        options.result_callback = [this](const GoalHandleSingle::WrappedResult & result) {
            if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
             //   RCLCPP_INFO(this->get_logger(), "Reached (0,0)!");
                if (chain_start_slalom_) {
                   // RCLCPP_INFO(this->get_logger(), "Chain: Starting Slalom...");
                    startSlalom();
                }
            }
        };
        single_action_client_->async_send_goal(goal, options);
    }

    void startSlalom() {
      //  RCLCPP_INFO(this->get_logger(), "Slalom Activated!");
        current_group_idx_ = 0;
        auto_slalom_active_ = true;
        last_send_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME); 
        sendRollingGoal(0.0, -10.0); // 传入一个较小的y，确保第一组点不被跳过
    }

    // void monitorProgress() {
    //     if (!auto_slalom_active_ || is_switching_ || current_group_idx_ >= groups_.size()) return;

    //     try {
    //         auto t = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
    //         double rx = t.transform.translation.x;
    //         double ry = t.transform.translation.y;

    //         int last_pt_idx = groups_[current_group_idx_].back();
    //         const auto& target = all_pts_[last_pt_idx];

    //         double dist = std::hypot(rx - target.x, ry - target.y);
    //         // 判定阈值放宽，适应高速
    //         if (dist < 0.6 || ry > (target.y - 0.05)) {
    //             if (current_group_idx_ + 1 < groups_.size()) {
    //                 current_group_idx_++;
    //                 sendRollingGoal(rx, ry);
    //             } else {
    //                 RCLCPP_INFO_ONCE(this->get_logger(), "Slalom Mission Completed!");
    //             }
    //         }
    //     } catch (...) {}
    // }

void monitorProgress() {
    if (!auto_slalom_active_ || is_switching_ || current_group_idx_ >= groups_.size()) return;

    try {
        auto t = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
        double rx = t.transform.translation.x;
        double ry = t.transform.translation.y;

        int last_pt_idx = groups_[current_group_idx_].back();
        const auto& target = all_pts_[last_pt_idx];

        double dist = std::hypot(rx - target.x, ry - target.y);

        // 判定是否需要切换到下一组
        if (dist < 0.6 || ry > (target.y - 0.05)) {
            if (current_group_idx_ + 1 < groups_.size()) {
                current_group_idx_++;
                // 强制清除冷却，确保切换瞬间能发点
                last_send_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME); 
                sendRollingGoal(rx, ry);
            } else {
                // 已经到达最后一组的最后一个点附近
              //  RCLCPP_INFO_ONCE(this->get_logger(), "Slalom Mission Completed!");
                auto_slalom_active_ = false; // 任务完成，停止监控
            }
        } 
        // --- 新增：保底逻辑 ---
        // 如果当前是最后一组，且 Nav2 可能因为某种原因没收到终点（比如之前的 Action 结束了）
        // 且距离终点还很远，则持续尝试发送直到成功
        else if (current_group_idx_ == groups_.size() - 1 && dist > 0.3) {
             sendRollingGoal(rx, ry);
        }

    } catch (...) {}
}


    void sendRollingGoal(double rx, double ry) {
        if ((this->now() - last_send_time_).seconds() < 0.3) return; 
        is_switching_ = true;
        last_send_time_ = this->now();
        
        auto goal_msg = NavigateThroughPoses::Goal();
        std::vector<int> combined_indices = groups_[current_group_idx_];
        if (current_group_idx_ + 1 < groups_.size()) {
            combined_indices.insert(combined_indices.end(), groups_[current_group_idx_+1].begin(), groups_[current_group_idx_+1].end());
        }

        for (int idx : combined_indices) {
            const auto& pt = all_pts_[idx];
            // 针对最后两组 Y 轴密集做的优化：将过滤阈值从 0.15 增大到 0.4
            if (ry > (pt.y + 0.4)) continue; 
            goal_msg.poses.push_back(generatePose(pt));
        }

        // 保底逻辑：如果过滤完了，发本组最后一个点，防止 Action 僵死
        if (goal_msg.poses.empty()) {
            goal_msg.poses.push_back(generatePose(all_pts_[groups_[current_group_idx_].back()]));
        }

        auto options = rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions();
        options.goal_response_callback = [this](auto) { is_switching_ = false; };
        options.result_callback = [this](const auto &) { is_switching_ = false; };
        
        action_client_->async_send_goal(goal_msg, options);
      //  RCLCPP_INFO(this->get_logger(), "Group %zu sent. Target count: %zu", current_group_idx_, goal_msg.poses.size());
    }

    geometry_msgs::msg::PoseStamped generatePose(const Point& pt) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header.frame_id = "map";
        ps.header.stamp = this->now();
        ps.pose.position.x = pt.x;
        ps.pose.position.y = pt.y;
        tf2::Quaternion q;
        q.setRPY(0, 0, pt.yaw);
        ps.pose.orientation = tf2::toMsg(q);
        return ps;
    }
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    
    struct termios oldt, newt;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);

    auto node = std::make_shared<SlalomFinalDecisionNode>();
    rclcpp::spin(node);

    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    rclcpp::shutdown();
    return 0;
}