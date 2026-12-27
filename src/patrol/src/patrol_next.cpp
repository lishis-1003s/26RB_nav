#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>
#include <string>
#include <regex>
#include <chrono>

using namespace std::chrono_literals;

class MultiPointPatrol : public rclcpp::Node
{
public:
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    MultiPointPatrol() : Node("patrol_next")
    {
        // 声明参数
        this->declare_parameter("goal_points", 
            "[[4.47, 0.36, 0.0], [4.47, -2.99, 0.0], [4.47, 0.36, 0.0], [4.47, -2.99, 0.0]]");
        this->declare_parameter("loop_patrol", true);
        this->declare_parameter("wait_time_at_goal", 2.0);
        this->declare_parameter("goal_timeout", 60.0);
        this->declare_parameter("max_retries", 3);

        // 创建发布者
        flag_publisher_ = this->create_publisher<std_msgs::msg::Int32>("patrol_flag", 10);
        status_publisher_ = this->create_publisher<std_msgs::msg::String>("patrol_status", 10);
        goal_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("current_goal", 10);

        // 创建Action客户端
        action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

        // 参数变更回调
        param_callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&MultiPointPatrol::onParameterEvent, this, std::placeholders::_1));

        // 解析目标点
        parseGoalPoints();

        // 启动定时器
        start_patrol_timer_ = this->create_wall_timer(
            1s, [this]() { this->tryStartPatrol(); });

        RCLCPP_INFO(this->get_logger(), "多点巡逻节点已启动，等待导航服务器...");
    }

private:
    struct Point {
        double x, y, yaw;
        Point(double x_val = 0.0, double y_val = 0.0, double yaw_val = 0.0) 
            : x(x_val), y(y_val), yaw(yaw_val) {}
    };

    // 成员变量
    rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr flag_publisher_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_publisher_;
    rclcpp::TimerBase::SharedPtr start_patrol_timer_;
    rclcpp::TimerBase::SharedPtr next_goal_timer_;
    rclcpp::TimerBase::SharedPtr timeout_timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

    std::vector<Point> goal_points_;
    size_t current_goal_index_ = 0;
    bool patrol_started_ = false;
    bool is_navigating_ = false;
    int retry_count_ = 0;
    double goal_timeout_ = 60.0;
    int max_retries_ = 3;
    bool loop_patrol_ = true;
    double wait_time_at_goal_ = 2.0;

    // 参数变更处理
    rcl_interfaces::msg::SetParametersResult onParameterEvent(
        const std::vector<rclcpp::Parameter> &parameters)
    {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        for (const auto &param : parameters) {
            if (param.get_name() == "goal_points") {
                parseGoalPoints();
                RCLCPP_INFO(this->get_logger(), "目标点参数已更新");
            } else if (param.get_name() == "loop_patrol") {
                loop_patrol_ = param.as_bool();
            } else if (param.get_name() == "wait_time_at_goal") {
                wait_time_at_goal_ = param.as_double();
            } else if (param.get_name() == "goal_timeout") {
                goal_timeout_ = param.as_double();
            } else if (param.get_name() == "max_retries") {
                max_retries_ = param.as_int();
            }
        }
        return result;
    }

    // 解析目标点（使用正则表达式）
    void parseGoalPoints()
    {
        std::string goal_points_str = this->get_parameter("goal_points").as_string();
        goal_points_.clear();

        // 提取所有数字
        std::regex number_regex(R"(-?\d+\.?\d*)");
        std::sregex_iterator iter(goal_points_str.begin(), goal_points_str.end(), number_regex);
        std::sregex_iterator end;

        std::vector<double> values;
        while (iter != end) {
            try {
                values.push_back(std::stod(iter->str()));
            } catch (const std::exception& e) {
                RCLCPP_WARN(this->get_logger(), "解析数字失败: %s", iter->str().c_str());
            }
            ++iter;
        }

        // 每3个数值组成一个点 [x, y, yaw]
        for (size_t i = 0; i + 2 < values.size(); i += 3) {
            goal_points_.emplace_back(values[i], values[i+1], values[i+2]);
        }

        // 处理剩余2个值的情况
        if (values.size() % 3 == 2) {
            goal_points_.emplace_back(values[values.size()-2], values[values.size()-1], 0.0);
        }

        // 加载其他参数
        loop_patrol_ = this->get_parameter("loop_patrol").as_bool();
        wait_time_at_goal_ = this->get_parameter("wait_time_at_goal").as_double();
        goal_timeout_ = this->get_parameter("goal_timeout").as_double();
        max_retries_ = this->get_parameter("max_retries").as_int();

        RCLCPP_INFO(this->get_logger(), "解析到 %zu 个目标点", goal_points_.size());
        for (size_t i = 0; i < goal_points_.size(); ++i) {
            RCLCPP_INFO(this->get_logger(), "  目标点 %zu: [%.2f, %.2f, %.2f]", 
                       i + 1, goal_points_[i].x, goal_points_[i].y, goal_points_[i].yaw);
        }
    }

    // 尝试启动巡逻
    void tryStartPatrol()
    {
        if (patrol_started_) {
            start_patrol_timer_->cancel();
            return;
        }

        if (action_client_->wait_for_action_server(1s)) {
            patrol_started_ = true;
            start_patrol_timer_->cancel();
            publishStatus("开始巡逻");
            startPatrol();
        } else {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, 
                "等待导航服务器...");
        }
    }

    // 开始巡逻
    void startPatrol()
    {
        if (goal_points_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "没有目标点可巡逻");
            publishStatus("错误：无目标点");
            return;
        }

        if (current_goal_index_ >= goal_points_.size()) {
            if (loop_patrol_) {
                RCLCPP_INFO(this->get_logger(), "所有目标点已完成，重新开始巡逻");
                current_goal_index_ = 0;
                retry_count_ = 0;
            } else {
                RCLCPP_INFO(this->get_logger(), "巡逻完成，停止");
                publishStatus("巡逻完成");
                return;
            }
        }

        sendGoal(goal_points_[current_goal_index_]);
    }

    // 发送目标点
    void sendGoal(const Point& point)
    {
        if (!action_client_->wait_for_action_server(5s)) {
            RCLCPP_ERROR(this->get_logger(), "导航服务器不可用");
            handleNavigationFailure("服务器不可用");
            return;
        }

        auto goal_msg = NavigateToPose::Goal();
        goal_msg.pose.header.frame_id = "map";
        goal_msg.pose.header.stamp = this->now();
        goal_msg.pose.pose.position.x = point.x;
        goal_msg.pose.pose.position.y = point.y;
        goal_msg.pose.pose.orientation = createQuaternionFromYaw(point.yaw);

        // 发布当前目标可视化
        goal_publisher_->publish(goal_msg.pose);

        auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        
        // 目标反馈回调
        options.feedback_callback = 
            [this](GoalHandleNavigateToPose::SharedPtr, const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
                auto distance_remaining = feedback->distance_remaining;
                if (distance_remaining < 0.5) {
                    RCLCPP_DEBUG(this->get_logger(), "接近目标，剩余距离: %.2f", distance_remaining);
                }
            };

        // 结果回调
        options.result_callback = [this](const GoalHandleNavigateToPose::WrappedResult& result) {
            this->timeout_timer_->cancel();
            this->handleResult(result);
        };

        auto goal_handle_future = action_client_->async_send_goal(goal_msg, options);
        
        if (goal_handle_future.wait_for(5s) == std::future_status::timeout) {
            RCLCPP_ERROR(this->get_logger(), "发送目标超时");
            handleNavigationFailure("发送超时");
            return;
        }

        auto goal_handle = goal_handle_future.get();
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "目标被拒绝");
            handleNavigationFailure("目标被拒绝");
            return;
        }

        is_navigating_ = true;
        RCLCPP_INFO(this->get_logger(), "发送目标点 %zu/%zu: [%.2f, %.2f, %.2f] (重试: %d/%d)", 
                   current_goal_index_ + 1, goal_points_.size(),
                   point.x, point.y, point.yaw, retry_count_, max_retries_);

        publishStatus("前往目标点 " + std::to_string(current_goal_index_ + 1));

        // 设置超时定时器
        timeout_timer_ = this->create_wall_timer(
            std::chrono::duration<double>(goal_timeout_),
            [this]() {
                RCLCPP_ERROR(this->get_logger(), "导航超时");
                this->action_client_->async_cancel_all_goals();
                this->handleNavigationFailure("导航超时");
            });
    }

    // 处理导航结果
    void handleResult(const GoalHandleNavigateToPose::WrappedResult& result)
    {
        is_navigating_ = false;

        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
            RCLCPP_INFO(this->get_logger(), "成功到达目标点 %zu", current_goal_index_ + 1);
            publishStatus("到达目标点 " + std::to_string(current_goal_index_ + 1));
            
            // 发布标志
            auto flag_msg = std_msgs::msg::Int32();
            flag_msg.data = static_cast<int>(current_goal_index_ + 1);
            flag_publisher_->publish(flag_msg);

            retry_count_ = 0;
            nextGoal();
        } else {
            std::string reason;
            switch (result.code) {
                case rclcpp_action::ResultCode::ABORTED:
                    reason = "导航中止";
                    break;
                case rclcpp_action::ResultCode::CANCELED:
                    reason = "导航取消";
                    break;
                default:
                    reason = "未知错误";
            }
            RCLCPP_WARN(this->get_logger(), "目标点 %zu 导航失败: %s", 
                       current_goal_index_ + 1, reason.c_str());
            handleNavigationFailure(reason);
        }
    }

    // 处理导航失败
    void handleNavigationFailure(const std::string& reason)
    {
        is_navigating_ = false;
        retry_count_++;

        if (retry_count_ <= max_retries_) {
            RCLCPP_INFO(this->get_logger(), "重试目标点 %zu (%d/%d)", 
                       current_goal_index_ + 1, retry_count_, max_retries_);
            publishStatus("重试: " + reason);
            
            // 短暂延迟后重试
            next_goal_timer_ = this->create_wall_timer(
                3s, [this]() {
                    this->startPatrol();
                    next_goal_timer_->cancel();
                });
        } else {
            RCLCPP_ERROR(this->get_logger(), "目标点 %zu 重试次数耗尽，跳过", 
                        current_goal_index_ + 1);
            publishStatus("跳过: " + reason);
            retry_count_ = 0;
            current_goal_index_++;
            nextGoal();
        }
    }

    // 前往下一个目标点
    void nextGoal()
    {
        if (next_goal_timer_) {
            next_goal_timer_->cancel();
        }

        current_goal_index_++;

        next_goal_timer_ = this->create_wall_timer(
            std::chrono::duration<double>(wait_time_at_goal_),
            [this]() {
                RCLCPP_INFO(this->get_logger(), "等待结束，前往下一个目标点");
                this->startPatrol();
                next_goal_timer_->cancel();
            });
    }

    // 创建四元数
    geometry_msgs::msg::Quaternion createQuaternionFromYaw(double yaw)
    {
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw);
        return tf2::toMsg(q);
    }

    // 发布状态
    void publishStatus(const std::string& status)
    {
        auto msg = std_msgs::msg::String();
        msg.data = status;
        status_publisher_->publish(msg);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MultiPointPatrol>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}