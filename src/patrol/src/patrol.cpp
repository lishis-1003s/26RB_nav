#include <memory>
#include <vector>
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/float32.hpp"

using NavigationAction = nav2_msgs::action::NavigateToPose;
using NavigationActionClient = rclcpp_action::Client<NavigationAction>;
using NavigationActionGoalHandle = rclcpp_action::ClientGoalHandle<NavigationAction>;

class PubNavToPose : public rclcpp::Node{
public:
    PubNavToPose() : Node("pub_nav_to_pose"){
        action_client_ = rclcpp_action::create_client<NavigationAction>(this, "/navigate_to_pose");
        last_command = -1; //初始化 用于对比指令
        running_pub_ = this->create_subscription<std_msgs::msg::Float32>("/running",10,
        [this](const std_msgs::msg::Float32::SharedPtr msg){
            handleNavigationCommand(static_cast<int>(msg->data));
        });
    }
private:
    std::vector<NavigationAction::Goal> goals_ ={
        createGoal(0.00f,3.00f), //0
        createGoal(-1.98f,-2.56f), //1
        createGoal(-1.96f,0.23f), //2
        createGoal(0.60f,6.45f), //3
        createGoal(0.00f,0.00f)//4
        // createGoal(3.00f,0.00f) //5
    };
    std::vector<NavigationAction::Goal> patrol_goals_={
        createGoal(0.00f,3.00f), //a
        createGoal(-1.98f,-2.56f), //b
        createGoal(0.60f,6.45f) //c
    };
    enum class Systemstate { 
        Single_nav, //单点导航状态，接受指令打断
        Patrol_moving, //巡逻状态中，忽略巡逻指令打断，接受其他指令
        Processing //执行指令中，忽略所有指令
    };
    Systemstate current_state_ = Systemstate::Single_nav; //初始状态接受所有指令
    int current_patrol_index_ = 0;
    int last_command = -1;
    bool if_patrolling_ = false;
    NavigationActionClient::SharedPtr action_client_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr running_pub_;
    rclcpp::TimerBase::SharedPtr wait_timer_;
    
    //创建目标点
    NavigationAction::Goal createGoal(float x, float y) {
        NavigationAction::Goal goal;
        goal.pose.header.frame_id = "map";
        goal.pose.pose.position.x = x;
        goal.pose.pose.position.y = y;
        goal.pose.pose.orientation.w = 1.0; //默认朝向
        return goal;
    }
    
    //处理导航指令
    void handleNavigationCommand(int command){
        //指令去重
        if (command == last_command){
            return;
        }
        last_command = command;
        
        //状态检查
        if(current_state_ == Systemstate::Patrol_moving){
            if(command == 5){
                return; //巡逻移动中，忽略巡逻指令
            }
        }
        else if(current_state_ == Systemstate::Processing){
            return; //系统处理中，忽略指令
        }
        
        //设置处理中状态
        current_state_ = Systemstate::Processing;
        
        //处理指令
        if(command >= 0 && command <= 5){
            if(command == 5){
                handlePatrolCommand();
            }
            else{
                std::string point_name = "点" + std::string(1, 'A' + command);
                executeSingleNavigation(goals_[command], point_name);
            }
        }
        else{
            current_state_ = Systemstate::Single_nav;
        }
    }
    
    //处理巡逻指令
    void handlePatrolCommand(){
        if(!if_patrolling_){
            startPatrol();
        }
        else{
            if(current_state_ == Systemstate::Single_nav){
                //手动触发下一个巡逻点
                if(wait_timer_){
                    wait_timer_->cancel();
                }
                goToNextPatrolPoint();
            }
        }
    }
    
    //执行单点导航
    void executeSingleNavigation(const NavigationAction::Goal& goal, const std::string& description){
        if(if_patrolling_){
            stopPatrol();
        }
        
        current_state_ = Systemstate::Single_nav;
        
        auto send_goal_options = rclcpp_action::Client<NavigationAction>::SendGoalOptions();
        send_goal_options.result_callback = 
            [this, description](const NavigationActionGoalHandle::WrappedResult& result){
                current_state_ = Systemstate::Single_nav;
            };
            
        action_client_->async_send_goal(goal, send_goal_options);
    }
    
    //开始巡逻
    void startPatrol(){
        if_patrolling_ = true;
        current_state_ = Systemstate::Patrol_moving;
        current_patrol_index_ = 0;
        goToPatrolPoint(current_patrol_index_);
    }
    
    //停止巡逻
    void stopPatrol(){
        if(if_patrolling_){
            if_patrolling_ = false;
            current_state_ = Systemstate::Single_nav;
            
            if(wait_timer_){
                wait_timer_->cancel();
            }
            action_client_->async_cancel_all_goals();
        }
    }
    
    //前往巡逻点
    void goToPatrolPoint(int point_index){
        if(!if_patrolling_) return;
        
        current_state_ = Systemstate::Patrol_moving;
        current_patrol_index_ = point_index;
        
        auto send_goal_options = rclcpp_action::Client<NavigationAction>::SendGoalOptions();
        send_goal_options.result_callback = 
            [this, point_index](const NavigationActionGoalHandle::WrappedResult& result){
                if(!if_patrolling_) return;
                startPatrolWaiting();
            };
            
        action_client_->async_send_goal(patrol_goals_[point_index], send_goal_options);
    }
    
    //开始巡逻等待
    void startPatrolWaiting(){
        if(!if_patrolling_) return;
        
        current_state_ = Systemstate::Single_nav;
        
        wait_timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            [this](){
                if(if_patrolling_){
                    goToNextPatrolPoint();
                }
            });
    }
    
    //前往下一个巡逻点
    void goToNextPatrolPoint(){
        if(!if_patrolling_) return;
        
        if(wait_timer_){
            wait_timer_->cancel();
        }
        
        int next_index = (current_patrol_index_ + 1) % patrol_goals_.size();
        goToPatrolPoint(next_index);
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PubNavToPose>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}