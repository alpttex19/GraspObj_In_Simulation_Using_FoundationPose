#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简化的检测系统
"""

import time
import numpy as np
from typing import Dict, Any
from base import SubSystemBase, MessageType, SystemState, logger


class DetectorSystem(SubSystemBase):
    """目标检测系统"""

    def __init__(self):
        super().__init__("detector", 12348)
        self.detection_time = 2.0  # 模拟检测时间
        logger.info("检测系统已初始化")

    def detect_object(self, image_path: str):
        """检测物体位置"""
        # 模拟检测过程
        time.sleep(self.detection_time)

        # 返回模拟的检测结果
        # 实际应用中这里应该调用真实的检测算法
        object_transform = np.array(
            [
                [
                    0.9999999517026217,
                    2.5686209853062005e-24,
                    -0.00031079696630263986,
                    -0.25001554757930644,
                ],
                [1.6870530259632113e-24, 1.0, 1.369277821600483e-20, 0.7],
                [
                    0.00031079696630263986,
                    -1.3692778079010502e-20,
                    0.9999999517026217,
                    0.7354342700508718,
                ],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )

        return {
            "success": True,
            "object_pose": object_transform.tolist(),
            "confidence": 0.95,
            "object_class": "battery",
        }

    def handle_message(self, message: Dict[str, Any]):
        """处理消息"""
        msg_type = message.get("type")
        data = message.get("data", {})

        if msg_type == MessageType.DETECT_OBJECT and self.state == SystemState.IDLE:
            self.state = SystemState.DETECTING
            self.image_path = data.get("image_path")
            self.start_detection_time = time.time()

    def update(self):
        """更新逻辑"""
        if self.state == SystemState.DETECTING:
            # 检查是否有图像路径
            if not hasattr(self, "image_path") or not self.image_path:
                logger.error("未提供图像路径")
                self.send_response(
                    MessageType.DETECTION_COMPLETED,
                    {"success": False, "error": "未提供图像路径"},
                )
                self.state = SystemState.IDLE
                return

            # 检查检测是否完成
            if time.time() - self.start_detection_time >= self.detection_time:
                logger.info("开始目标检测...")

                try:
                    result = self.detect_object(self.image_path)
                    logger.info(f"检测完成，置信度: {result['confidence']}")

                    self.send_response(MessageType.DETECTION_COMPLETED, result)

                except Exception as e:
                    logger.error(f"检测失败: {e}")
                    self.send_response(
                        MessageType.DETECTION_COMPLETED,
                        {"success": False, "error": str(e)},
                    )

                self.state = SystemState.IDLE


if __name__ == "__main__":
    system = DetectorSystem()
    system.run()
