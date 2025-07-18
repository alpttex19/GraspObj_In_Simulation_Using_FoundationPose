#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简化的机器人控制系统 - 基础模块
"""

import json
import logging
import socket
import time
from enum import Enum
from typing import Dict, Any
import yaml

# 日志配置
logging.basicConfig(
    level=logging.INFO, format="%(asctime)s - %(name)s - %(levelname)s - %(message)s"
)
logger = logging.getLogger(__name__)


# 读取配置
def load_config(file_path="config/simulation_params.yaml"):
    try:
        with open(file_path, "r", encoding="utf-8") as file:
            return yaml.safe_load(file)
    except FileNotFoundError:
        logger.warning(f"配置文件 {file_path} 未找到，使用默认配置")
        return {}


SEQUENCE_CONFIG = load_config()


class MessageType:
    """消息类型定义"""

    # 系统控制
    IDLE = "idle"
    START_TASK = "start_task"
    TASK_COMPLETED = "task_completed"
    ERROR = "error"

    # 相机更新
    UPDATE_CAMERA = "update_camera"
    CAMERA_UPDATED = "camera_updated"

    # 图像捕获
    CAPTURE_IMAGES = "capture_images"
    CAPTURE_COMPLETED = "capture_completed"

    # 目标检测
    DETECT_OBJECT = "detect_object"
    DETECTION_COMPLETED = "detection_completed"

    CONVERT_OBJ_POSE = "convert_object_pose"
    CONVERT_COMPLETED = "convert_completed"

    # 运动规划和执行
    PLAN_MOTION = "plan_motion"
    PLAN_COMPLETED = "plan_completed"
    EXECUTE_MOTION = "execute_motion"
    MOTION_COMPLETED = "motion_completed"


class SystemState(Enum):
    """系统状态枚举"""

    IDLE = "idle"
    UPDATING_CAMERA = "updating_camera"
    CAPTURING_IMAGES = "capturing_images"
    DETECTING = "detecting"
    CONVERTING_OBJ_POSE = "converting_obj_pose"
    PLANNING_MOTION = "planning_motion"
    EXECUTING_MOTION = "executing_motion"
    ERROR = "error"


class MessageBroker:
    """消息代理 - 处理系统间通信"""

    def __init__(self):
        self.listen_port = 12340
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("0.0.0.0", self.listen_port))
        self.socket.settimeout(0.1)

        self.system_ports = {
            "mujoco": 12345,
            "blender": 12346,
            "detector": 12348,
            "joint_controller": 12349,
        }

        self.is_running = True
        logger.info("消息代理已启动")

    def send_message(self, target_system: str, message_type: str, data: Dict[str, Any]):
        """发送消息到指定系统"""
        if target_system not in self.system_ports:
            logger.error(f"未知系统: {target_system}")
            return False

        message = {
            "type": message_type,
            "timestamp": time.time(),
            "sender": "controller",
            "data": data,
        }

        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.sendto(
                json.dumps(message).encode(),
                ("localhost", self.system_ports[target_system]),
            )
            sock.close()
            logger.info(f"发送消息到 {target_system}: {message_type}")
            return True
        except Exception as e:
            logger.error(f"发送消息失败 {target_system}: {e}")
            return False

    def listen_for_messages(self):
        """监听消息"""
        try:
            data, addr = self.socket.recvfrom(4096)
            message = json.loads(data.decode())
            return message
        except socket.timeout:
            return None
        except Exception as e:
            logger.error(f"接收消息错误: {e}")
            return None

    def close(self):
        """关闭连接"""
        self.is_running = False
        self.socket.close()


class SubSystemBase:
    """子系统基类"""

    def __init__(self, system_name: str, listen_port: int):
        self.system_name = system_name
        self.listen_port = listen_port
        self.state = SystemState.IDLE
        self.is_running = True

        # 设置UDP监听
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(("0.0.0.0", listen_port))
        self.socket.settimeout(0.1)

        logger.info(f"{system_name} 系统已启动")

    def send_response(
        self, message_type: str, data: Dict[str, Any], target_port: int = 12340
    ):
        """发送响应消息"""
        message = {
            "type": message_type,
            "timestamp": time.time(),
            "sender": self.system_name,
            "data": data,
        }

        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.sendto(json.dumps(message).encode(), ("localhost", target_port))
            sock.close()
        except Exception as e:
            logger.error(f"{self.system_name} 发送响应失败: {e}")

    def listen_for_commands(self):
        """监听命令"""
        try:
            data, addr = self.socket.recvfrom(4096)
            message = json.loads(data.decode())
            self.handle_message(message)
        except socket.timeout:
            pass
        except Exception as e:
            logger.error(f"{self.system_name} 监听错误: {e}")

    def handle_message(self, message: Dict[str, Any]):
        """处理消息 - 子类重写"""
        pass

    def update(self):
        """更新逻辑 - 子类重写"""
        pass

    def run(self):
        """运行主循环"""
        while self.is_running:
            self.listen_for_commands()
            self.update()
            time.sleep(0.1)

    def stop(self):
        """停止系统"""
        self.is_running = False
        self.socket.close()
        logger.info(f"{self.system_name} 系统已停止")
