#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import blenderproc as bproc
import numpy as np
import imageio, os, sys
from pathlib import Path
from typing import Dict, Any
import cv2
import numpy as np
from matplotlib import pyplot as plt

# 确保能找到base模块
script_dir = os.path.dirname(os.path.realpath(__file__))
if script_dir not in sys.path:
    sys.path.append(script_dir)


from base import SubSystemBase, MessageType, SystemState, logger


class BlenderSystem(SubSystemBase):
    """Blender渲染系统"""

    def __init__(self, width=640, height=480, output_dir=f"drone_picture_now"):
        super().__init__("blender", 12346)

        # 渲染参数
        self.width = width
        self.height = height
        self.fovy_deg = 72.5376526571421

        # 输出目录
        self.output_dir = Path(output_dir)
        self.rgb_dir = self.output_dir / "rgb"
        self.depth_dir = self.output_dir / "depth"
        self.mask_dir = self.output_dir / "masks"
        self._create_directories()

        # 初始化BlenderProc
        self._initialize_blenderproc()

        self.frame_counter = 0
        logger.info("Blender系统已初始化")

    def _create_directories(self):
        """创建输出目录"""
        for dir_path in [self.output_dir, self.rgb_dir, self.depth_dir, self.mask_dir]:
            dir_path.mkdir(parents=True, exist_ok=True)

    def _initialize_blenderproc(self):
        """初始化BlenderProc"""
        bproc.init()

        # 加载场景
        bproc.loader.load_blend("scene.blend")

        # 设置光源
        light = bproc.types.Light()
        light.set_location([0, 0, 5])
        light.set_energy(500)

        # 设置渲染器
        bproc.camera.set_resolution(self.width, self.height)
        self._setup_camera_intrinsics()
        bproc.renderer.enable_depth_output(
            activate_antialiasing=True,
            antialiasing_distance_max=10.0,
            convert_to_distance=True,
        )

    def _setup_camera_intrinsics(self):
        """设置相机内参"""
        fovy_rad = np.radians(self.fovy_deg)
        fy = float(self.height / (2 * np.tan(fovy_rad / 2)))
        fx = fy
        cx = self.width / 2.0
        cy = self.height / 2.0

        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float32)
        # 保存内参矩阵
        intrinsics_file = os.path.join(self.output_dir, "cam_K.txt")
        with open(intrinsics_file, "w") as f:
            # 按指定格式保存内参矩阵
            f.write(f"{K[0, 0]:.18e} {K[0, 1]:.18e} {K[0, 2]:.18e}\n")
            f.write(f"{K[1, 0]:.18e} {K[1, 1]:.18e} {K[1, 2]:.18e}\n")
            f.write(f"{K[2, 0]:.18e} {K[2, 1]:.18e} {K[2, 2]:.18e}\n")
        logger.info(f"Camera intrinsics saved to: {intrinsics_file}")
        bproc.camera.set_intrinsics_from_K_matrix(K, self.width, self.height)

    def set_camera_pose(self, transform_matrix):
        """设置相机位姿"""
        bproc.camera.add_camera_pose(np.array(transform_matrix), frame=1)

    def detect_light_blue_box_advanced(self, image_path, output_path=None):
        """
        高级版本：使用更精确的颜色检测和形状分析
        """

        # 读取图像
        image = cv2.imread(image_path)
        if image is None:
            print(f"无法读取图像: {image_path}")
            return None

        image_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        original_image = image_rgb.copy()

        # 转换为LAB颜色空间，对光照变化更鲁棒
        lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)

        # 同时在HSV和LAB空间进行检测
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # HSV空间的淡蓝色检测
        lower_blue_hsv = np.array([90, 30, 30])
        upper_blue_hsv = np.array([130, 255, 255])
        mask_hsv = cv2.inRange(hsv, lower_blue_hsv, upper_blue_hsv)

        # RGB空间的淡蓝色检测
        lower_blue_rgb = np.array([100, 150, 180])  # 淡蓝色的RGB范围
        upper_blue_rgb = np.array([200, 255, 255])
        mask_rgb = cv2.inRange(image_rgb, lower_blue_rgb, upper_blue_rgb)

        # 合并两个掩码
        mask_combined = cv2.bitwise_or(mask_hsv, mask_rgb)

        # 更精细的形态学操作
        kernel_close = np.ones((5, 5), np.uint8)
        kernel_open = np.ones((3, 3), np.uint8)

        mask_combined = cv2.morphologyEx(mask_combined, cv2.MORPH_CLOSE, kernel_close)
        mask_combined = cv2.morphologyEx(mask_combined, cv2.MORPH_OPEN, kernel_open)

        # 寻找轮廓
        contours, _ = cv2.findContours(
            mask_combined, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        # 创建最终掩码
        final_mask = np.zeros(mask_combined.shape, dtype=np.uint8)

        # 分析轮廓
        for contour in contours:
            area = cv2.contourArea(contour)

            # 过滤小区域
            if area < 200:
                continue

            # 计算轮廓的凸包
            hull = cv2.convexHull(contour)
            hull_area = cv2.contourArea(hull)

            # 计算凸性比率
            if hull_area > 0:
                solidity = area / hull_area
                if solidity > 0.8:  # 形状相对规整
                    # 计算边界矩形
                    x, y, w, h = cv2.boundingRect(contour)
                    aspect_ratio = w / h

                    # 检查是否为方框形状
                    if 0.3 < aspect_ratio < 3.0:
                        cv2.fillPoly(final_mask, [contour], 255)

        # 应用高斯模糊到掩码边缘，使过渡更自然
        final_mask_blur = cv2.GaussianBlur(final_mask, (5, 5), 0)

        # 保存结果
        if output_path:
            result_bgr = cv2.cvtColor(final_mask_blur, cv2.COLOR_RGB2BGR)
            cv2.imwrite(output_path, result_bgr)
            print(f"结果已保存到: {output_path}")

        return final_mask

    def render_frame(self, frame_name="frame"):
        """渲染帧"""
        data = bproc.renderer.render()

        if not data or "colors" not in data or len(data["colors"]) == 0:
            logger.error("渲染失败")
            return None

        rgb = data["colors"][0]
        depth = data["depth"][0] if "depth" in data else None

        # 保存RGB图像
        rgb_path = self.rgb_dir / f"{frame_name}.png"
        imageio.imwrite(str(rgb_path), rgb)

        # 保存深度图像
        if depth is not None:
            depth_mm = (depth * 1000.0).astype(np.uint16)
            depth_mm = np.clip(depth_mm, 0, 65535)
            depth_path = self.depth_dir / f"{frame_name}.png"
            imageio.imwrite(str(depth_path), depth_mm)

        logger.info(f"帧已保存: {rgb_path}")

        self.detect_light_blue_box_advanced(
            image_path=str(rgb_path),
            output_path=str(self.mask_dir / f"{frame_name}.png"),
        )

    def handle_message(self, message: Dict[str, Any]):
        """处理消息"""
        msg_type = message.get("type")
        data = message.get("data", {})
        logger.info(f"blender:{msg_type}, {data}")

        if msg_type == MessageType.CAPTURE_IMAGES and self.state == SystemState.IDLE:
            self.state = SystemState.CAPTURING_IMAGES
            self.camera_transform = data.get("camera_transform")

    def update(self):
        """更新逻辑"""
        if self.state == SystemState.CAPTURING_IMAGES:
            try:
                self.state = SystemState.IDLE
                # 设置相机位姿
                if self.camera_transform:
                    self.set_camera_pose(self.camera_transform)

                # 渲染图像
                frame_name = f"{self.frame_counter:04d}"
                self.render_frame(frame_name)

                self.frame_counter += 1

                # 发送完成响应
                response_data = {
                    "success": True,
                    "image_path": str(self.output_dir),
                    "frame_count": int(self.frame_counter),
                }

                self.send_response(MessageType.CAPTURE_COMPLETED, response_data)

            except Exception as e:
                logger.error(f"图像捕获失败: {e}")
                self.send_response(
                    MessageType.CAPTURE_COMPLETED, {"success": False, "error": str(e)}
                )


if __name__ == "__main__":
    system = BlenderSystem()
    system.run()
