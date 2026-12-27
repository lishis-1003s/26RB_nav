#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
import yaml
import os

class ZoneRecorder(Node):
    def __init__(self):
        super().__init__('zone_recorder')
        self.subscription = self.create_subscription(PointStamped, '/clicked_point', self.point_callback, 10)
        self.temp_points = []
        self.yaml_path = 'zones.yaml' 
        print("操作指南: \n1. 在 Rviz 中使用 'Publish Point' 选点 (至少3个点)\n2. 终端输入区域名保存；输入 'clear' 重置当前点")

    def point_callback(self, msg):
        self.temp_points.extend([round(msg.point.x, 3), round(msg.point.y, 3)])
        print(f"当前点数: {len(self.temp_points)//2}")

    def save(self, zone_name):
        if len(self.temp_points) < 6:
            print("错误：点数不足以构成多边形！")
            return
        
        data = {}
        # 如果文件存在，先读取现有区域
        if os.path.exists(self.yaml_path):
            with open(self.yaml_path, 'r') as f:
                content = yaml.safe_load(f) or {}
                data = content.get('/**', {}).get('ros__parameters', {}).get('zones', {})
        
        # 添加新区域
        data[zone_name] = self.temp_points
        # 封装为 ROS 2 参数格式
        output = {'/**': {'ros__parameters': {'zones': data}}}
        
        with open(self.yaml_path, 'w') as f:
            yaml.dump(output, f)
        
        print(f"区域 '{zone_name}' 已保存至 {self.yaml_path}。")
        self.temp_points = []

def main():
    rclpy.init()
    node = ZoneRecorder()
    import threading
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    
    while rclpy.ok():
        cmd = input("请输入区域名（如 supply_area）: ").strip()
        if cmd == 'clear':
            node.temp_points = []
            print("已清置当前点。")
        elif cmd:
            node.save(cmd)

if __name__ == '__main__':
    main()