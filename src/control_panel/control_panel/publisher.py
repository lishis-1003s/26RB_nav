import rclpy
from rclpy.node import Node
from rm_interfaces.msg import GameState
from auto_aim_interfaces.msg import Target
from std_msgs.msg import String,Bool,Int16,Int8
from geometry_msgs.msg import PoseStamped
import time


class Panel_Publisher(Node):

    def __init__(self,node_name='control_panel_pub'):
        super().__init__(node_name)
        self.game_state_publisher_=self.create_publisher(GameState,'game_state_sim',10)
        self.timer_=self.create_timer(1,self.timer_callback)

        
        self.game_state=GameState()
        self.game_state.game_progress=0 #比赛开始标志
        self.game_state.stage_remain_time=420 #剩余时间倒计时
        self.game_state.current_hp=700 #血量
        self.game_state.bullet_remaining_17mm=400 #弹丸量
        self.game_state.blue_outpost_hp=1000 #没用上
        self.game_state.outpost_flag=1000 #没用上
        self.game_state.blue_base_hp=1000 #基地血量
        self.game_state.red_base_hp=1000 #没用上
        self.game_state.fortress_flag=4#堡垒标志
        self.game_state.hero_trapezoid_flag=2#是否保护英雄标志
        self.game_state.project_protect_flag=2 #工程机器人

        
    def set_game_state(self,game_progress,stage_remain_time,current_hp,bullet_remaining_17mm,blue_outpost_hp,outpost_flag,blue_base_hp,red_base_hp,fortress_flag,hero_trapezoid_flag):
        self.game_state.game_progress=game_progress
        self.game_state.stage_remain_time=stage_remain_time
        self.game_state.current_hp=current_hp
        self.game_state.bullet_remaining_17mm=bullet_remaining_17mm
        self.game_state.blue_outpost_hp=blue_outpost_hp
        self.game_state.outpost_flag=outpost_flag
        self.game_state.blue_base_hp=blue_base_hp
        self.game_state.red_base_hp=red_base_hp
        self.game_state.fortress_flag=fortress_flag#堡垒标志
        self.game_state.hero_trapezoid_flag=hero_trapezoid_flag#是否保护英雄标志
        self.game_progess.project_protect_flag=project_protect_flag#工程机器人

        
    def timer_callback(self):
        if(self.game_state.stage_remain_time>0):
            self.game_state.stage_remain_time=self.game_state.stage_remain_time-1
        else:
            self.game_state.game_progress=5
        
        
