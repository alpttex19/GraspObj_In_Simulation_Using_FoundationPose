#!/usr/bin/env python3
"""
更新的MuJoCo主程序 - 与系统控制器协调工作
"""

import mujoco
import mujoco.viewer
import time
import socket
import threading
import numpy as np
import cv2
import os
import json
from datetime import datetime
import logging



from base import SubSystemBase,MessageType, SystemState, logger

# 配置参数
SIMULATION_SPEED_FACTOR = 5.0
HEIGHT = 480
WIDTH = 640
data_lock = threading.Lock()

class MuJoCoController(SubSystemBase):
    """MuJoCo控制器类"""
    
    def __init__(self, model_path: str = "./jaka_description_mj/main.xml"):

        super().__init__("mujoco", 12345)
        
        # 加载模型
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        
        # 获取执行器名称
        self.actuator_names = [self.model.actuator(i).name for i in range(self.model.nu)]
        
        # 相机设置
        self.camera_name = "eye"
        self.camera_id = None
        self.setup_camera()
        
        # 图像保存设置
        self.setup_image_saving()
        
        # 控制标志
        self.is_running = True
        self.last_capture_time = time.time()
        self.last_pose_send_time = time.time()
        self.frame_count = 0
    
    def setup_camera(self):
        """设置相机"""
        try:
            self.camera_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_CAMERA, self.camera_name
            )
        except:
            self.camera_id = None

        
    
    def setup_image_saving(self):
        """设置图像保存"""
        self.output_folder = self.create_image_folder()
        
        # 计算相机内参
        if self.camera_id is not None:
            self.K, self.fx, self.fy, self.cx, self.cy = self.calculate_camera_intrinsics()
    
    def create_image_folder(self):
        """创建图像文件夹"""
        folder_name = "drone_picture"
        if not os.path.exists(folder_name):
            os.makedirs(folder_name)
        
        # 创建子目录
        for subdir in ["mj_rgb", "rgb", "depth"]:
            subdir_path = os.path.join(folder_name, subdir)
            if not os.path.exists(subdir_path):
                os.makedirs(subdir_path)
        
        return folder_name
    
    def calculate_camera_intrinsics(self):
        """计算相机内参"""
        fovy_deg = self.model.cam_fovy[self.camera_id] * 180 / np.pi
        fovy_rad = np.radians(fovy_deg)
        
        # 计算焦距
        fy = float(HEIGHT / (2 * np.tan(fovy_rad / 2)))
        fx = fy
        cx = float(WIDTH) / 2.0
        cy = float(HEIGHT) / 2.0
        
        # 构造内参矩阵
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
        
        # 保存内参矩阵
        intrinsics_file = os.path.join(self.output_folder, "cam_K.txt")
        with open(intrinsics_file, "w") as f:
            f.write(f"{K[0, 0]:.18e} {K[0, 1]:.18e} {K[0, 2]:.18e}\n")
            f.write(f"{K[1, 0]:.18e} {K[1, 1]:.18e} {K[1, 2]:.18e}\n")
            f.write(f"{K[2, 0]:.18e} {K[2, 1]:.18e} {K[2, 2]:.18e}\n")

        return K, fx, fy, cx, cy
    
    def update_joint(self, ctrl_dict):
        """UDP命令接收线程"""   
        # 应用关节角度
        with data_lock:
            for key, value in ctrl_dict.items():
                if key in self.actuator_names:
                    actuator_id = self.actuator_names.index(key)
                    self.data.ctrl[actuator_id] = value
    
    def save_camera_image(self):
        """保存相机图像"""
        if self.camera_id is None:
            return

        # 创建渲染器
        renderer = mujoco.Renderer(self.model, height=HEIGHT, width=WIDTH)
        
        # 渲染相机视图
        with data_lock:
            renderer.update_scene(self.data, camera=self.camera_name)
            pixels = renderer.render()
        
        # 转换为OpenCV格式
        image_bgr = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        
        # 保存到多个位置（为了兼容性）
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
        
        # 保存到MuJoCo RGB目录
        mj_filename = os.path.join(
            self.output_folder, "mj_rgb", 
            f"frame_{self.frame_count:06d}_{timestamp}.jpg"
        )
        cv2.imwrite(mj_filename, image_bgr)
        
        # 保存到通用RGB目录（为检测模块准备）
        rgb_filename = os.path.join(
            self.output_folder, "rgb", 
            f"{self.frame_count:04d}.png"
        )
        cv2.imwrite(rgb_filename, image_bgr)
     
    
    def get_camera_tf(self):
        """发送相机位姿到Blender"""
        if self.camera_id is None:
            return

        with data_lock:
            # 获取相机位置和旋转矩阵
            cam_pos = self.data.cam_xpos[self.camera_id].copy()
            cam_rot_mat = self.data.cam_xmat[self.camera_id].reshape(3, 3).copy()
        
        # 构造变换矩阵
        transform_matrix = np.eye(4)
        transform_matrix[:3, :3] = cam_rot_mat
        transform_matrix[:3, 3] = cam_pos

        return transform_matrix
    
    def run_simulation(self):
        """运行仿真主循环"""
        
        # 启动查看器
        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            # 设置相机视角
            viewer.cam.distance = 3.0
            viewer.cam.lookat[0] = 0.0
            viewer.cam.lookat[1] = 0.0
            viewer.cam.lookat[2] = 0.5
            viewer.cam.elevation = -20
            viewer.cam.azimuth = 180
            
            logger.info("MuJoCo查看器已启动")
            
            # 仿真循环
            while viewer.is_running() and self.is_running:
                step_start = self.data.time
                
                # 步进仿真
                with data_lock:
                    mujoco.mj_step(self.model, self.data)
                
                # 更新查看器
                viewer.sync()
                
                # 控制仿真速度
                time_until_next_step = (
                    self.model.opt.timestep - (self.data.time - step_start)
                ) / SIMULATION_SPEED_FACTOR
                
                if time_until_next_step > 0:
                    time.sleep(time_until_next_step)


    def handle_message(self, message):
        msg_type = message.get("type", "")
        data = message.get("data", {})
        if msg_type == MessageType.UPDATE_CAMERA and self.state == SystemState.IDLE:
            logger.info("mujoco: updating camera")
            self.state = SystemState.UPDATING_CAMERA

        elif msg_type == MessageType.PLAN_MOTION:
            logger.info("mujoco: calculating object pose")
            self.state = SystemState.PLANNING_MOTION
            self.target_obj_pose_on_camera = data

        elif msg_type == MessageType.MOVE_TO_TARGET:
            logger.info("mujoco: moving to target")
            self.state = SystemState.MOVING_TO_TARGET
            self.ctrl_data_dict = data

    def update(self):
        if self.state == SystemState.UPDATING_CAMERA:
            transform_matrix = self.get_camera_tf()
            # 准备数据
            camera_data = {
                "success": True,
                "transform_matrix": transform_matrix.tolist(),
            }
            self.send_to_main(message_type=MessageType.UPDATE_CAMERA, data=camera_data, send_port=12346)
            self.state = SystemState.IDLE

        if self.state == SystemState.PLANNING_MOTION:
            self.target_obj_on_world = self.target_obj_pose_on_camera
            logger.info(f"message_type:{MessageType.PLAN_MOTION}")
            self.send_to_main(message_type=MessageType.PLAN_MOTION, data=self.target_obj_on_world, send_port=12349)
            self.state = SystemState.IDLE
        
        if (self.state == SystemState.MOVING_TO_TARGET) and (self.ctrl_data_dict is not None):
            self.update_joint(ctrl_dict=self.ctrl_data_dict)
            self.state = SystemState.IDLE


if __name__ == "__main__":
    mujoco_controller = MuJoCoController(model_path="./jaka_description_mj/main.xml")
    simulation_thread = threading.Thread(
            target=mujoco_controller.run_simulation,
            daemon=True
        )
    simulation_thread.start()

    mujoco_controller.run()
    