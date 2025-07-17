
import json
import logging
import socket
import threading
import time
from enum import Enum
from typing import Dict, Any
import numpy as np

from base import SystemState, MessageBroker, MessageType,  logger


class SimplifiedMainController:
    """简化主控制器 - 只负责消息转发和任务流程控制"""
    
    def __init__(self):
        self.broker = MessageBroker()
        self.current_task_step = 0
        self.task_running = False
        
        # 任务步骤定义
        self.task_steps = [
            {"step": "update_camera", "target": "mujoco", "message": MessageType.UPDATE_CAMERA},
            {"step": "capture_images", "target": "blender", "message": MessageType.CAPTURE_IMAGES},
            {"step": "detect_object", "target": "detector", "message": MessageType.BEGIN_DETECT}, 
            {"step": "plan_motion", "target": "mujoco", "message": MessageType.PLAN_MOTION},
            {"step": "execute_motion", "target": "joint_publisher", "message": MessageType.MOVE_TO_TARGET},
            {"step": "execute_motion", "target": "joint_publisher", "message": MessageType.IDLE}
        ]
        
        logger.info("Simplified main controller initialized")
        
    def start_task(self):
        """启动任务"""
        logger.info("Starting task sequence...")
        self.task_running = True
        self.current_task_step = 0
        self.execute_next_step()
        
    def execute_next_step(self):
        """执行下一个任务步骤"""
        if self.current_task_step >= len(self.task_steps):
            logger.info("Task sequence completed!")
            self.task_running = False
            self.current_task_step = 0
            return
            
        step = self.task_steps[self.current_task_step]
        logger.info(f"Executing step {self.current_task_step + 1}: {step['step']}")
        
        if step["target"] == "all":
            self.broker.broadcast_message(step["message"], {})
        else:
            self.broker.send_to_system(step["target"], step["message"], {})
            
    def handle_step_completion(self, sender: str, message_type: str, data: Dict[str, Any]):
        """处理步骤完成消息"""
        if not self.task_running:
            return
            
        # 根据不同的完成消息推进任务
        step_completion_map = {
            MessageType.CAMERA_UPDATE_COMPLETED : 0,
            MessageType.CAPTURE_COMPLETED: 1,
            MessageType.DETECTION_COMPLETED: 2,
        }
        
        expected_step = step_completion_map.get(message_type)
        if expected_step is not None and expected_step == self.current_task_step:
            logger.info(f"Step {self.current_task_step + 1} completed")

            if message_type == MessageType.CAMERA_UPDATE_COMPLETED and data.get("success"):
                self.broker.send_to_system(target_system="blender", message_type=MessageType.CAPTURE_IMAGES, data=data)
            
            if message_type == MessageType.CAPTURE_COMPLETED and data.get("success"):
                self.broker.send_to_system(target_system="detector", message_type=MessageType.BEGIN_DETECT, data=data)

            if message_type == MessageType.DETECTION_COMPLETED and data.get("success"):
                self.broker.send_to_system(target_system="mujoco", message_type=MessageType.PLAN_MOTION, data=data)

            self.current_task_step += 1
            time.sleep(1.0)  # 短暂延时
            self.execute_next_step()
        else:
            logger.warning(f"Unexpected completion message: sender: {sender},{message_type} at step {self.current_task_step}")
            
    def run(self):
        """主运行循环"""
        logger.info("Main controller running...")
        self.start_task()
        
        while self.broker.is_running:
            message = self.broker.listen_for_messages()
            if message:
                self.handle_message(message)
            time.sleep(0.1)
            
    def handle_message(self, message: Dict[str, Any]):
        """处理收到的消息"""
        msg_type = message.get("type")
        sender = message.get("sender", "unknown")
        data = message.get("data", {})
        
        logger.debug(f"Received from {sender}: {msg_type}")
        
        # 处理不同类型的消息
        if msg_type == "start_task":
            self.start_task()
        elif msg_type == "emergency_stop":
            logger.warning("Emergency stop received!")
            self.broker.broadcast_message("emergency_stop", {})
            self.task_running = False
        elif msg_type in [MessageType.CAMERA_UPDATE_COMPLETED, MessageType.CAPTURE_COMPLETED, MessageType.DETECTION_COMPLETED]:
            self.handle_step_completion(sender, msg_type, data)
        elif msg_type == "error":
            logger.error(f"Error from {sender}: {data.get('message', 'Unknown error')}")
            self.broker.broadcast_message("system_error", {"error_source": sender})
        elif msg_type == "status_update":
            logger.info(f"Status from {sender}: {data.get('status', 'Unknown')}")


if __name__ == "__main__":
     # 默认运行主控制器
    controller = SimplifiedMainController()
    controller.run()