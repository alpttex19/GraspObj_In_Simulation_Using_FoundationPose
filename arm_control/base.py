#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简化主控制器 - 只负责消息广播和转发
各子系统自主管理状态转换
"""

import json
import logging
import socket
import threading
import time
from enum import Enum
from typing import Dict, Any
import numpy as np
import yaml

# 配置日志
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger(__name__)



# 读取YAML文件
def read_yaml_file(file_path):
    with open(file_path, 'r', encoding='utf-8') as file:
        data = yaml.safe_load(file)
    return data

SEQUENCE_CONFIG = read_yaml_file('config/simulation_params.yaml')


class MessageType:
    """消息类型枚举"""
    IDLE = "idle"
    UPDATE_CAMERA = "update_camera"
    CAMERA_UPDATE_COMPLETED = "camera_update_completed"
    CAPTURE_IMAGES = "capture_images"
    CAPTURE_COMPLETED = "capture_complete"

    BEGIN_DETECT = "begin_detect"
    DETECTION_COMPLETED = "detection_completed"

    PLAN_MOTION = "plan_motion"

    MOVE_TO_TARGET = "move_to_target"

class SystemState(Enum):
    """系统状态枚举"""
    IDLE = "idle"
    UPDATING_CAMERA = "updating_camera"
    CAPTURING_IMAGES = "capturing_images"
    DETECTING = "detecting"
    PLANNING_MOTION = "planning_motion"
    MOVING_TO_TARGET = "moving_to_target"
    GRASPING = "grasping"
    DELIVERING = "delivering"
    PLACING_BATTERY = "placing_battery"
    RESETTING = "resetting"
    ERROR = "error"


class MessageBroker:
    """消息代理 - 负责消息的广播和转发"""
    
    def __init__(self):
        self.listen_port = 12340
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("0.0.0.0", self.listen_port))
        self.socket.settimeout(0.1)
        
        # 子系统端口映射
        self.system_ports = {
            "mujoco": 12345,
            "blender": 12346,
            "detector": 12348,
            "joint_publisher": 12349
        }
        
        self.is_running = True
        logger.info("Message broker initialized on port 12340")
        
    def broadcast_message(self, message_type: str, data: Dict[str, Any], exclude_sender: str = None):
        """广播消息给所有子系统"""
        message = {
            "type": message_type,
            "timestamp": time.time(),
            "sender": "main_controller",
            "data": data
        }
        
        for system, port in self.system_ports.items():
            if exclude_sender and system == exclude_sender:
                continue
                
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.sendto(json.dumps(message).encode(), ("localhost", port))
                sock.close()
            except Exception as e:
                logger.error(f"Failed to send to {system}: {e}")
                
        logger.info(f"Broadcasted: {message_type}")
        
    def send_to_system(self, target_system: str, message_type: str, data: Dict[str, Any]):
        """发送消息给指定子系统"""
        if target_system not in self.system_ports:
            logger.error(f"Unknown system: {target_system}")
            return
            
        message = {
            "type": message_type,
            "timestamp": time.time(),
            "sender": "main_controller",
            "data": data
        }
        logger.info(f"{message_type}, {data}")
        
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.sendto(json.dumps(message).encode(), ("localhost", self.system_ports[target_system]))
            sock.close()
            logger.info(f"Sent to {target_system}: {message_type}")
        except Exception as e:
            logger.error(f"Failed to send to {target_system}: {e}")
            
    def listen_for_messages(self):
        """监听来自子系统的消息"""
        try:
            data, addr = self.socket.recvfrom(4096)
            message = json.loads(data.decode())
            return message
        except socket.timeout:
            return None
        except Exception as e:
            logger.error(f"Error receiving message: {e}")
            return None
            
    def close(self):
        """关闭连接"""
        self.is_running = False
        self.socket.close()


# 简化的子系统基类
class SubSystemBase:
    """简化的子系统基类"""
    def __init__(self, system_name: str, listen_port: int):
        self.system_name = system_name
        self.listen_port = listen_port
        self.state = SystemState.IDLE
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("0.0.0.0", listen_port))
        self.socket.settimeout(0.1)
        self.is_running = True
        
    def send_to_main(self, message_type: str, data: dict, send_port:int=12340):
        """发送消息到主控制器"""
        message = {
            "type": message_type,
            "timestamp": time.time(),
            "sender": self.system_name,
            "data": data
        }
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.sendto(json.dumps(message).encode(), ("localhost", send_port))
            sock.close()
            time.sleep(0.1)
        except Exception as e:
            logger.error(f"Failed to send to main: {e}")
            
    def listen_for_commands(self):
        """监听命令"""
        try:
            data, addr = self.socket.recvfrom(4096)
            message = json.loads(data.decode())
            self.handle_message(message)
        except socket.timeout:
            pass
        except Exception as e:
            logger.error(f"{self.system_name} listen error: {e}")
            
    def handle_message(self, message):
        """处理消息 - 子类重写"""
        pass
        
    def run(self):
        """运行循环"""
        logger.info(f"{self.system_name} started")
        while self.is_running:
            self.listen_for_commands()
            self.update()
            time.sleep(0.1)
            
    def update(self):
        """更新逻辑 - 子类重写"""
        pass