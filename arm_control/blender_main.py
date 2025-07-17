#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import blenderproc as bproc
import numpy as np
import imageio, os, sys
from pathlib import Path
from typing import Dict, Any

# 确保能找到base模块
script_dir = os.path.dirname(os.path.realpath(__file__))
if script_dir not in sys.path:
    sys.path.append(script_dir)


from base import SubSystemBase, MessageType, SystemState, logger

class BlenderSystem(SubSystemBase):
    """Blender渲染系统"""
    
    def __init__(self, width=640, height=480, output_dir="./drone_picture"):
        super().__init__("blender", 12346)
        
        # 渲染参数
        self.width = width
        self.height = height
        self.fovy_deg = 72.5376526571421
        
        # 输出目录
        self.output_dir = Path(output_dir)
        self.rgb_dir = self.output_dir / "rgb"
        self.depth_dir = self.output_dir / "depth"
        self._create_directories()
        
        # 初始化BlenderProc
        self._initialize_blenderproc()
        
        self.frame_counter = 0
        logger.info("Blender系统已初始化")
    
    def _create_directories(self):
        """创建输出目录"""
        for dir_path in [self.output_dir, self.rgb_dir, self.depth_dir]:
            dir_path.mkdir(parents=True, exist_ok=True)
    
    def _initialize_blenderproc(self):
        """初始化BlenderProc"""
        bproc.init()
        
        # 加载场景
        bproc.loader.load_blend("scene_1.blend")
        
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
            convert_to_distance=True
        )
    
    def _setup_camera_intrinsics(self):
        """设置相机内参"""
        fovy_rad = np.radians(self.fovy_deg)
        fy = float(self.height / (2 * np.tan(fovy_rad / 2)))
        fx = fy
        cx = self.width / 2.0
        cy = self.height / 2.0
        
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float32)
        bproc.camera.set_intrinsics_from_K_matrix(K, self.width, self.height)
    
    def set_camera_pose(self, transform_matrix):
        """设置相机位姿"""
        bproc.camera.add_camera_pose(np.array(transform_matrix), frame=1)
    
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
        return str(rgb_path)
    
    def handle_message(self, message: Dict[str, Any]):
        """处理消息"""
        msg_type = message.get("type")
        data = message.get("data", {})
        
        if msg_type == MessageType.CAPTURE_IMAGES and self.state == SystemState.IDLE:
            self.state = SystemState.CAPTURING_IMAGES
            self.camera_transform = data.get("camera_transform")
    
    def update(self):
        """更新逻辑"""
        if self.state == SystemState.CAPTURING_IMAGES:
            try:
                # 设置相机位姿
                if self.camera_transform:
                    self.set_camera_pose(self.camera_transform)
                
                # 渲染图像
                frame_name = f"{self.frame_counter:04d}"
                image_path = self.render_frame(frame_name)
                
                self.frame_counter += 1
                
                # 发送完成响应
                response_data = {
                    "success": True,
                    "image_path": image_path,
                    "frame_count": self.frame_counter
                }
                
                self.send_response(MessageType.CAPTURE_COMPLETED, response_data)
                
            except Exception as e:
                logger.error(f"图像捕获失败: {e}")
                self.send_response(MessageType.CAPTURE_COMPLETED, {
                    "success": False,
                    "error": str(e)
                })
            
            self.state = SystemState.IDLE

if __name__ == "__main__":
    system = BlenderSystem()
    system.run()