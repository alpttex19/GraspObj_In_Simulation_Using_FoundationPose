import time

from base import SubSystemBase, MessageType, SystemState, logger


class DetectorSystem(SubSystemBase):
    """目标检测系统"""

    def __init__(self):
        super().__init__("detector", 12348)
        self.detecting = False

    def handle_message(self, message):
        msg_type = message.get("type")

        if msg_type == MessageType.BEGIN_DETECT and self.state == SystemState.IDLE:
            logger.info("Detector: Starting object detection")
            self.state = SystemState.DETECTING
            self.detecting = True
        else:
            self.state = SystemState.IDLE
            self.detecting = False

    def update(self):
        if self.detecting and self.state == SystemState.DETECTING:
            # 模拟检测过程
            time.sleep(3.0)  # 模拟检测时间
            self.detecting = False
            self.state = SystemState.IDLE

            transform = [
                [
                    -0.1266051506150792,
                    0.9324356190612252,
                    -0.33843012889463914,
                    -0.14754370831255284,
                ],
                [
                    -0.9413734960291823,
                    -0.2204947386180735,
                    -0.25533901232585243,
                    0.4663149493563576,
                ],
                [
                    -0.3127092528396425,
                    0.2862619194857332,
                    0.9056859481303745,
                    0.4729813634865583,
                ],
                [0.0, 0.0, 0.0, 1.0],
            ]

            # 模拟检测结果
            detection_result = {
                "success": True,
                "transform": transform,
                "confidence": 0.95,
            }

            logger.info("Detector: Detection completed")
            self.send_to_main(
                message_type=MessageType.DETECTION_COMPLETED, data=detection_result
            )


if __name__ == "__main__":
    detector = DetectorSystem()
    detector.run()
