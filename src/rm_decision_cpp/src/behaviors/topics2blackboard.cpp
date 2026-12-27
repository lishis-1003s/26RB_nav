#include "rm_decision_cpp/behaviors/topics2blackboard.hpp"
#include <cstdio> // 必须包含，用于 sscanf 解析字符串

using namespace BT;

namespace rm_decision
{
  Topics2Blackboard::Topics2Blackboard(const std::string &name, const NodeConfig &config, 
                                       std::shared_ptr<rclcpp::Node> node, 
                                       std::shared_ptr<tf2_ros::Buffer> tf_buffer, 
                                       std::shared_ptr<tf2_ros::TransformListener> tf_listener) 
  : SyncActionNode(name, config), node_(node), tf_buffer_(tf_buffer), tf_listener_(tf_listener)
  {
    // 1. 获取坐标系与超时参数
    bool use_costmap;
    node_->get_parameter_or<bool>("use_costmap", use_costmap, true);
    std::string global_frame;
    node_->get_parameter_or<std::string>("global_frame", global_frame, "map");
    to_frame_ = use_costmap ? "map" : global_frame;
    
    tracking_timeout_s_ = node_->get_parameter("tracking_timeout_s").as_double();

    // 2. 裁判系统订阅 (rm_interfaces/msg/GameState)
    std::string game_state_topic_name;
    node_->get_parameter("game_state_topic_name", game_state_topic_name);
    game_state_sub_ = node_->create_subscription<rm_interfaces::msg::GameState>(
        game_state_topic_name, 10,
        std::bind(&Topics2Blackboard::game_state_callback_, this, std::placeholders::_1));

    // 3. 自瞄消息订阅 (关键：修改为 rm_interfaces::msg::AutoAimTarget)
    std::string target_topic_name;
    node_->get_parameter("target_topic_name", target_topic_name);
    target_sub_ = node_->create_subscription<rm_interfaces::msg::AutoAimTarget>(
      target_topic_name, 10,
      std::bind(&Topics2Blackboard::target_callback_, this, std::placeholders::_1));
      danger_zone_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/danger_zone", 10);
    last_tracking_time_ = node_->now();

    // --- 新增：初始化补给状态锁，防止启动时黑板变量未定义的错误 ---
    setOutput("is_supplying", false);
    setOutput("high_ground_done", false);
  }

  NodeStatus Topics2Blackboard::tick()
  {
    check_subscriber_();
    return NodeStatus::SUCCESS;
  }

  PortsList Topics2Blackboard::providedPorts()
  {
    return {
        OutputPort<std::uint16_t>("current_hp"),
        OutputPort<std::uint8_t>("game_progress"),
        OutputPort<std::uint16_t>("stage_remain_time"),
        OutputPort<std::uint8_t>("armor_id"),
        OutputPort<std::uint8_t>("hurt_type"),
        OutputPort<std::uint16_t>("blue_outpost_hp"),
        OutputPort<std::uint16_t>("outpost_flag"),
        OutputPort<std::uint16_t>("blue_base_hp"),
        OutputPort<std::uint16_t>("red_base_hp"),
        OutputPort<std::uint16_t>("bullet_remaining_17mm"),
        OutputPort<std::uint8_t>("fortress_flag"),
        OutputPort<std::uint8_t>("hero_trapezoid_flag"),
        OutputPort<std::uint8_t>("engineer_protection_flag"),
        OutputPort<std::uint8_t>("defensive_flag"),
        OutputPort<std::uint8_t>("teamfight_flag"),
        OutputPort<std::uint8_t>("fight_flag"),
        OutputPort<std::uint8_t>("fightbase_flag"),
        OutputPort<std::uint8_t>("can_flag"),
        OutputPort<std::uint8_t>("can2can_flag"),
        OutputPort<bool>("tracking"),
        OutputPort<std::string>("target_armor_id"),
        OutputPort<uint8_t>("target_armor_id_num"),
        OutputPort<geometry_msgs::msg::PoseStamped>("target_position"),
        OutputPort<bool>("is_target_in_dangerous_zone"),
       
        BidirectionalPort<bool>("is_supplying"), 
        BidirectionalPort<bool>("high_ground_done") 
    };
  }

  void Topics2Blackboard::game_state_callback_(const rm_interfaces::msg::GameState::SharedPtr msg)
  {
    game_state_ = *msg;
    setOutput("current_hp", game_state_->current_hp); //血量
    setOutput("game_progress", game_state_->game_progress); //比赛状态 4开始
    setOutput("stage_remain_time", game_state_->stage_remain_time); //比赛倒计时
    setOutput("armor_id", game_state_->armor_id); //id
    setOutput("hurt_type", game_state_->hurt_type); //可有可无
    setOutput("blue_outpost_hp", game_state_->blue_outpost_hp);//蓝方前哨
    setOutput("outpost_flag", game_state_->outpost_flag);//红方
    setOutput("blue_base_hp", game_state_->blue_base_hp);//蓝方基地
    setOutput("red_base_hp", game_state_->red_base_hp);//红方
    setOutput("bullet_remaining_17mm", game_state_->bullet_remaining_17mm);//剩余弹丸数目
    setOutput("fortress_flag", game_state_->fortress_flag);//堡垒标志
    setOutput("hero_trapezoid_flag", game_state_->hero_trapezoid_flag);//英雄
    setOutput("engineer_protection_flag", game_state_->engineer_protection_flag);//工程
    setOutput("defensive_flag", game_state_->defensive_flag);//防守
    setOutput("teamfight_flag", game_state_->teamfight_flag);//进攻
    setOutput("fight_flag", game_state_->fight_flag);//进攻
    setOutput("fightbase_flag", game_state_->fightbase_flag);
    setOutput("can_flag", game_state_->can_flag);
    setOutput("can2can_flag", game_state_->can2can_flag);
  
  }
void Topics2Blackboard::target_callback_(const rm_interfaces::msg::AutoAimTarget::SharedPtr msg)
{
    // 
    bool is_supplying = false;
    getInput("is_supplying", is_supplying);
    if (is_supplying) {
        target_received_ = false; 
        return;
    }
                                                                     
    // 2. 直接构造 PoseStamped（）
    geometry_msgs::msg::PoseStamped camera_pose;
    
    
    camera_pose.header.stamp = rclcpp::Time(0); 
    camera_pose.header.frame_id = "gimbal_link"; 
    
    camera_pose.pose.position.x = -(msg->y);
    camera_pose.pose.position.y = (msg->x);
    camera_pose.pose.position.z = 0.0;
    camera_pose.pose.orientation.w = 1.0;

    try
    {
        // 
        target_pose_ = tf_buffer_->transform(camera_pose, to_frame_);
        target_pose_.header.stamp = node_->now();

        double tx = target_pose_.pose.position.x;
        double ty = target_pose_.pose.position.y;
        bool in_danger = (tx >= 9.69 && tx <= 7.2) && (ty >= -2.72 && ty <= 0.5);
        
        //  RCLCPP_INFO(rclcpp::get_logger("target"),
        //         "%.2f,%.2f,%d,%d", 
        //         tx,ty,in_danger,target_armor_id_num_ );

        setOutput("is_target_in_dangerous_zone", in_danger);

        std_msgs::msg::Bool danger_msg;
        danger_msg.data = in_danger;
        danger_zone_pub_->publish(danger_msg);
        
        target_armor_id_ = std::to_string(msg->target_id);
        target_armor_id_num_ = static_cast<uint8_t>(msg->target_id); 
        target_received_ = true;

        // 
        setOutput("tracking", true);
        setOutput("target_armor_id", target_armor_id_);//
        setOutput("target_armor_id_num", target_armor_id_num_); //
        setOutput("target_position", target_pose_);//
      


        
        last_tracking_time_ = node_->now();
    }
    

    catch (const tf2::TransformException &ex)
    {
        // RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, 
        //                      "自瞄目标坐标转换失败 (gimbal_link -> %s): %s", 
        //                      to_frame_.c_str(), ex.what());
    }
}

  void Topics2Blackboard::check_subscriber_()
  {
    if(!game_state_)
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "裁判系统数据缺失");
      setOutput<std::uint16_t>("current_hp", 0);
      setOutput<std::uint8_t>("game_progress", 0);
      setOutput<std::uint16_t>("stage_remain_time", 0);
      setOutput<std::uint8_t>("armor_id", 0);
      setOutput<std::uint8_t>("hurt_type", 0);
      setOutput<std::uint16_t>("blue_outpost_hp", 0);
      setOutput<std::uint16_t>("outpost_flag", 0);
      setOutput<std::uint16_t>("blue_base_hp", 0);
      setOutput<std::uint16_t>("red_base_hp", 0);
      setOutput<std::uint16_t>("bullet_remaining_17mm", 0);
      setOutput<std::uint8_t>("fortress_flag", 0);
      setOutput<std::uint8_t>("hero_trapezoid_flag", 0);
      setOutput<std::uint8_t>("engineer_protection_flag", 0);
      setOutput<std::uint8_t>("defensive_flag", 0);
      setOutput<std::uint8_t>("teamfight_flag", 0);
      setOutput<std::uint8_t>("fight_flag", 0);
      setOutput<std::uint8_t>("fightbase_flag", 0);
      setOutput<std::uint8_t>("can_flag", 0);
      setOutput<std::uint8_t>("can2can_flag", 0);
    }

    double elapsed = (node_->now() - last_tracking_time_).seconds();
    if (!target_received_ || elapsed > tracking_timeout_s_)
    {
      setOutput("tracking", false);
      setOutput("target_armor_id", std::string("None"));
      setOutput("target_armor_id_num", static_cast<std::uint8_t>(0));
      setOutput("is_target_in_dangerous_zone", false);

     
      std_msgs::msg::Bool danger_msg;
      danger_msg.data = false;
      danger_zone_pub_->publish(danger_msg);
    }
  }
} // namespace rm_decision