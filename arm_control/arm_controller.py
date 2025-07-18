#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简化的机器人主控制器
"""

import time
from typing import Dict, Any
from base import MessageBroker, MessageType, logger


class RobotController:
    """机器人主控制器 - 协调各子系统执行任务"""

    def __init__(self):
        self.broker = MessageBroker()
        self.current_step = 0
        self.task_running = False

        # 定义任务流程
        self.task_sequence = [
            {
                "step": "update_camera",
                "target": "mujoco",
                "message": MessageType.UPDATE_CAMERA,
            },
            {
                "step": "capture_images",
                "target": "blender",
                "message": MessageType.CAPTURE_IMAGES,
            },
            {
                "step": "detect_object",
                "target": "detector",
                "message": MessageType.DETECT_OBJECT,
            },
            {
                "step": "convert_object_pose",
                "target": "mujoco",
                "message": MessageType.CONVERT_OBJ_POSE,
            },
            {
                "step": "plan_motion",
                "target": "joint_controller",
                "message": MessageType.PLAN_MOTION,
            },
            {
                "step": "execute_motion",
                "target": "joint_controller",
                "message": MessageType.EXECUTE_MOTION,
            },
        ]

        # 步骤完成映射
        self.step_completion_map = {
            MessageType.CAMERA_UPDATED: 0,
            MessageType.CAPTURE_COMPLETED: 1,
            MessageType.DETECTION_COMPLETED: 2,
            MessageType.CONVERT_COMPLETED: 3,
            MessageType.PLAN_COMPLETED: 4,
            MessageType.MOTION_COMPLETED: 5,
        }

        logger.info("机器人控制器已初始化")

    def start_task(self):
        """启动任务序列"""
        logger.info("开始执行任务序列")
        self.task_running = True
        self.current_step = 0
        success = self.broker.send_message(
            self.task_sequence[0]["target"], self.task_sequence[0]["message"], data={}
        )
        if not success:
            logger.info(f"启动失败")

    def handle_step_completion(self, message_type: str, data: Dict[str, Any]):
        """处理步骤完成消息"""
        if not self.task_running:
            return

        expected_step = self.step_completion_map.get(message_type)
        if expected_step is None or expected_step != self.current_step:
            logger.warning(f"意外的完成消息: {message_type} 在步骤 {self.current_step}")
            return

        if not data.get("success", False):
            logger.error(
                f"步骤 {self.current_step + 1} 失败: {data.get('error', '未知错误')}"
            )
            self.task_running = False
            return

        logger.info(f"步骤 {self.current_step + 1} 完成")

        # 传递数据到下一步
        self.pass_data_to_next_step(data)

        # 进入下一步
        self.current_step += 1
        time.sleep(0.5)  # 短暂延时

    def pass_data_to_next_step(self, data: Dict[str, Any]):
        """将数据传递给下一步"""
        if self.current_step + 1 >= len(self.task_sequence):
            logger.info("任务序列完成")
            self.task_running = False
            return

        next_step = self.task_sequence[self.current_step + 1]
        success = True

        # 根据步骤类型传递特定数据
        if next_step["step"] == "capture_images" and "transform_matrix" in data:
            success = self.broker.send_message(
                next_step["target"],
                next_step["message"],
                {"camera_transform": data["transform_matrix"]},
            )
        elif next_step["step"] == "detect_object" and "image_path" in data:
            success = self.broker.send_message(
                next_step["target"],
                next_step["message"],
                {"image_path": data["image_path"]},
            )
        elif next_step["step"] == "convert_object_pose" and "obj_pose_on_cam" in data:
            success = self.broker.send_message(
                next_step["target"],
                next_step["message"],
                {"obj_pose_on_cam": data["obj_pose_on_cam"]},
            )
        elif next_step["step"] == "plan_motion" and "object_pose" in data:
            success = self.broker.send_message(
                next_step["target"],
                next_step["message"],
                {"target_pose": data["object_pose"]},
            )
        if not success:
            logger.error(f"步骤 {self.current_step + 1} 执行失败")
            self.task_running = False

    def handle_message(self, message: Dict[str, Any]):
        """处理接收到的消息"""
        msg_type = message.get("type")
        sender = message.get("sender", "unknown")
        data = message.get("data", {})

        logger.debug(f"收到来自 {sender} 的消息: {msg_type}")

        if msg_type == MessageType.START_TASK:
            self.start_task()
        elif msg_type in self.step_completion_map:
            self.handle_step_completion(msg_type, data)
        elif msg_type == MessageType.ERROR:
            logger.error(f"来自 {sender} 的错误: {data.get('message', '未知错误')}")
            self.task_running = False
        else:
            logger.debug(f"未处理的消息类型: {msg_type}")

    def run(self):
        """运行主控制循环"""
        logger.info("机器人控制器开始运行")

        # 自动启动任务
        self.start_task()

        try:
            while self.broker.is_running:
                message = self.broker.listen_for_messages()
                if message:
                    self.handle_message(message)
                time.sleep(0.1)
        except KeyboardInterrupt:
            logger.info("收到中断信号，正在停止...")
        finally:
            self.broker.close()
            logger.info("机器人控制器已停止")


if __name__ == "__main__":
    controller = RobotController()
    controller.run()
