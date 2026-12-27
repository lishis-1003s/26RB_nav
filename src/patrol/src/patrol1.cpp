#include <memory>
#include <vector>
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/float32.hpp"

using NavigationAction = nav2_msgs::action::NavigateToPose;
using NavigationActionClient = rclcpp_action::Client<NavigationAction>;
using NavigationActionGoalHandle = rclcpp_action::ClientGoalHandle<NavigationAction>;

class SimpleNavToPoseClient : public rclcpp::Node {
public:
  SimpleNavToPoseClient() : Node("simple_nav_to_pose_client") {
    action_client_ = rclcpp_action::create_client<NavigationAction>(
      this, "/navigate_to_pose");

    // /running 话题
    running_sub_ = this->create_subscription<std_msgs::msg::Float32>(
      "/running", 10, 
      [this](const std_msgs::msg::Float32::SharedPtr msg) {
        handleNavigationCommand(static_cast<int>(msg->data));
      });
  }

private:
  // 目标点定义
  std::vector<NavigationAction::Goal> goals_ = {
    createGoal(1.00f, 0.00f),  // 0: 
    createGoal(2.74f, -1.00f),   // 1: 
    createGoal(4.00f, -1.00f),   // 2: 
    createGoal(5.63f, -2.74f),   // 4: 
    createGoal(-0.7f, -1.90f)    // 5: 
  };
  
  std::vector<NavigationAction::Goal> patrol_goals_ = {
    createGoal(3.00f, 0.00f),  // 点1
    createGoal(0.00f, 0.00f) 
    // createGoal(5.63f, -2.74f),   // 4: 
    // createGoal(-0.7f, -1.90f)     // 点2
  };

  // 巡逻状态标记
  enum PatrolState {
    PATROL_IDLE,      // 空闲状态
    PATROL_MOVING,    // 正在移动中
    PATROL_ARRIVED,   // 已到达巡逻点，等待
    PATROL_WAITING    // 到达点后等待中
  };
  
  PatrolState patrol_state_ = PATROL_IDLE;
  size_t current_patrol_index_ = 0;
  bool is_patrolling_ = false;
  rclcpp::TimerBase::SharedPtr wait_timer_;

  NavigationAction::Goal createGoal(float x, float y) {
    NavigationAction::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.w = 1.0;
    return goal;
  }

  void handleNavigationCommand(int command) {
    RCLCPP_INFO(this->get_logger(), "导航指令: %d, 当前状态: %d", command, patrol_state_);
    
    switch(command) {
      case 0:
        stopPatrol();
        executeNavigation(goals_[0], "0");
        break;
      case 1:
        stopPatrol();
        executeNavigation(goals_[1], "1");
        break;
      case 2:
        stopPatrol();
        executeNavigation(goals_[2], "2");
        break;
      case 3:
        handlePatrolCommand();
        break;
      case 4:
        stopPatrol();
        executeNavigation(goals_[3], "4");
        break;
      case 5:
        stopPatrol();
        executeNavigation(goals_[4], "5");
        break;
      default:
        RCLCPP_WARN(this->get_logger(), "未知指令: %d", command);
    }
  }

  void handlePatrolCommand() {
    if (!is_patrolling_) {
      startPatrol();
    } else {
      switch(patrol_state_) {
        case PATROL_ARRIVED:
          goToNextPatrolPoint();
          break;
        case PATROL_WAITING:
          if (wait_timer_) {
            wait_timer_->cancel();
          }
          goToNextPatrolPoint();
          break;
        case PATROL_MOVING:
          break;
        case PATROL_IDLE:
          // 开始巡逻
          startPatrol();
          break;
      }
    }
  }

  void executeNavigation(const NavigationAction::Goal& goal, const std::string& description) {
    RCLCPP_INFO(this->get_logger(), "开始%s导航", description.c_str());
    
    auto send_goal_options = rclcpp_action::Client<NavigationAction>::SendGoalOptions();
    send_goal_options.result_callback = 
      [this, description](const NavigationActionGoalHandle::WrappedResult& result) {
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(this->get_logger(), "%s导航完成", description.c_str());
        } else {
          RCLCPP_WARN(this->get_logger(), "%s导航失败", description.c_str());
        }
      };

    action_client_->async_send_goal(goal, send_goal_options);
  }

  void startPatrol() {
    is_patrolling_ = true;
    patrol_state_ = PATROL_MOVING;
    current_patrol_index_ = 0;
    executePatrolPoint(current_patrol_index_);
  }

  void stopPatrol() {
    if (is_patrolling_) {
      RCLCPP_INFO(this->get_logger(), "停止");
      is_patrolling_ = false;
      patrol_state_ = PATROL_IDLE;
      current_patrol_index_ = 0;
      
      // 取消等待定时器
      if (wait_timer_) {
        wait_timer_->cancel();
      }
      
      action_client_->async_cancel_all_goals();
    }
  }

  void executePatrolPoint(size_t index) {
    if (!is_patrolling_ || index >= patrol_goals_.size()) {
      return;
    }

    patrol_state_ = PATROL_MOVING;
    current_patrol_index_ = index;
    
    auto goal = patrol_goals_[index];
    RCLCPP_INFO(this->get_logger(), "巡逻点%d", index + 1);
    
    auto send_goal_options = rclcpp_action::Client<NavigationAction>::SendGoalOptions();
    
    send_goal_options.result_callback = 
      [this, index](const NavigationActionGoalHandle::WrappedResult& result) {
        if (!is_patrolling_) return;
        
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(this->get_logger(), "到达点%d", index + 1);
          patrol_state_ = PATROL_ARRIVED;
          
          // 到达后d定时器
          wait_timer_ = this->create_wall_timer(
            std::chrono::seconds(5),
            [this]() {
              if (is_patrolling_ && patrol_state_ == PATROL_ARRIVED) {
                goToNextPatrolPoint();
              }
            });
            
        } else {
          patrol_state_ = PATROL_ARRIVED; // 失败也标记为到达
        }
      };

    action_client_->async_send_goal(goal, send_goal_options);
  }

  void goToNextPatrolPoint() {
    if (!is_patrolling_) return;
    
    // 取消之前的定时器
    if (wait_timer_) {
      wait_timer_->cancel();
    }
    
    // 计算下一个巡逻点
    size_t next_index = (current_patrol_index_ + 1) % patrol_goals_.size();
    executePatrolPoint(next_index);
  }

  NavigationActionClient::SharedPtr action_client_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr running_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimpleNavToPoseClient>());
  rclcpp::shutdown();
  return 0;
}