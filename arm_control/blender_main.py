import blenderproc as bproc
import numpy as np
import mathutils
from pathlib import Path
import os
import trimesh
import socket
import json
import threading
import time, sys
import imageio

# 确保能找到base模块
script_dir = os.path.dirname(os.path.realpath(__file__))
if script_dir not in sys.path:
    sys.path.append(script_dir)

from base import SubSystemBase,MessageType, SystemState, logger


class BlenderProcRenderer(SubSystemBase):
    def __init__(self, width=640, height=480, output_dir="./drone_picture"):
        super().__init__("blender", 12346)
        self.capture_count = 0
        self.target_captures = 1
        self.capturing = False

        self.fovy_deg = 72.5376526571421  # 相机的垂直视场角
        self.width = width
        self.height = height
        self.output_dir = Path(output_dir)
        self.rgb_dir = self.output_dir / "rgb"
        self.depth_dir = self.output_dir / "depth"
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.rgb_dir.mkdir(parents=True, exist_ok=True)
        self.depth_dir.mkdir(parents=True, exist_ok=True)

        self.frame_counter = 0

        # 初始化BlenderProc
        bproc.init()

        # 加载场景
        self.setup_scene()

        # 设置渲染器
        self.setup_renderer()

        # UDP接收相关
        self.is_running = True
        self.udp_socket = None
        self.udp_thread = None

        print(f"BlenderProc renderer initialized")
        print(f"Output directory: {self.output_dir}")

    def setup_scene(self):
        """设置场景"""
        # 加载Blender场景文件
        bproc.loader.load_blend("scene_1.blend")

        # 创建点光源
        self.setup_lights()

        print("Scene setup completed")

    def setup_lights(self):
        """设置光源"""
        lights_pos = [
            [0, 0, 5],
            # [4, -4, 7],
            # [0, 4, 7],
        ]

        for pos in lights_pos:
            light = bproc.types.Light()
            light.set_location(pos)
            light.set_energy(500)

        print("Lights setup completed")

    def setup_renderer(self):
        """设置渲染器"""
        # 设置相机分辨率
        bproc.camera.set_resolution(self.width, self.height)

        # 设置相机内参
        self.setup_camera_intrinsics()

        # 启用深度输出
        bproc.renderer.enable_depth_output(
            activate_antialiasing=True,
            antialiasing_distance_max=10.0,
            convert_to_distance=True,
        )

        print("Renderer setup completed")

    def setup_camera_intrinsics(self):
        """设置相机内参"""
        fovy_rad = np.radians(self.fovy_deg)
        fy = float(self.height / (2 * np.tan(fovy_rad / 2)))
        fx = fy
        cx = self.width / 2.0
        cy = self.height / 2.0
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float32)
        bproc.camera.set_intrinsics_from_K_matrix(K, self.width, self.height)

        print("Camera intrinsics setup completed")

    def set_camera_pose_from_mujoco(self, camera_data):
        """
        根据MuJoCo相机数据设置BlenderProc相机位置
        """
        # 获取相机位置和旋转矩阵
        transform_matrix = np.array(camera_data["transform_matrix"])

        # 设置相机位置
        bproc.camera.add_camera_pose(transform_matrix, frame=1)

        return True

    def render_frame(self, frame_name="frame"):
        """渲染当前帧"""

        # 渲染
        data = bproc.renderer.render()
        logger.info("#" * 50)

        if not data or "colors" not in data or len(data["colors"]) == 0:
            print("No render data available")
            return None

        rgb = data["colors"][0]
        depth = data["depth"][0] if "depth" in data else None

        # 保存RGB图像
        rgb_path = self.rgb_dir / f"{frame_name}.png"
        imageio.imwrite(str(rgb_path), rgb)

        # 保存深度图像
        if depth is not None:
            # 转换深度为毫米
            depth_mm = (depth * 1000.0).astype(np.uint16)
            depth_mm = np.clip(depth_mm, 0, 65535)

            depth_mm = (
                2000
                - (
                    2000
                    * ((depth_mm - depth_mm.min()) / (depth_mm.max() - depth_mm.min()))
                )
            ).astype(np.uint16)

            depth_path = self.depth_dir / f"{frame_name}.png"
            imageio.imwrite(str(depth_path), depth_mm)

            logger.info(f"Rendered frame saved:RGB: {rgb_path},Depth: {depth_path}")
        else:
            logger.info(f"RGB frame saved: {rgb_path}")

        return data

    def handle_message(self, message):
        msg_type = message.get("type")

        if msg_type == MessageType.UPDATE_CAMERA and self.state == SystemState.IDLE:
            logger.info("Blender: Updating Camera")
            self.camera_data = message.get("data")
            self.state = SystemState.UPDATING_CAMERA

        if msg_type == MessageType.CAPTURE_IMAGES:
            logger.info("Blender: Starting image capture")
            self.state = SystemState.CAPTURING_IMAGES
            self.capturing = True
            self.capture_count = 0

    def update(self):
        if self.state == SystemState.UPDATING_CAMERA:
            succuess = self.set_camera_pose_from_mujoco(self.camera_data)
            self.send_to_main(message_type=MessageType.CAMERA_UPDATE_COMPLETED, data={"success":succuess})
            self.state = SystemState.CAPTURING_IMAGES
        if self.capturing and self.state == SystemState.CAPTURING_IMAGES:
            self.capture_count += 1
            logger.error(f"{self.capture_count}")
            if self.capture_count <= self.target_captures:
                frame_name = f"{self.capture_count:04d}"
                self.render_frame(frame_name)
            else:
                self.capturing = False
                self.state = SystemState.IDLE
                logger.info("Blender: Image capture completed")
                self.send_to_main(
                    message_type=MessageType.CAPTURE_COMPLETED,
                    data={"success": True, "image_count": self.capture_count}
                )
                self.state == SystemState.IDLE
                

if __name__ == "__main__":
    """主函数"""
    # 创建渲染器
    renderer = BlenderProcRenderer(width=640, height=480, output_dir="./drone_picture")

    # 启动UDP接收
    renderer.run()
