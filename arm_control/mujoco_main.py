#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简化的MuJoCo系统
"""

from scipy.spatial import transform
import mujoco
import mujoco.viewer
import numpy as np
import threading
import time
from typing import Dict, Any
from base import SubSystemBase, MessageType, SystemState, logger


class MuJoCoSystem(SubSystemBase):
    """MuJoCo仿真系统"""

    def __init__(self, model_path: str = "./jaka_description_mj/main.xml"):
        super().__init__("mujoco", 12345)

        # 加载模型
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)

        # 相机设置
        self.camera_name = "eye"
        self.camera_id = self._get_camera_id()

        self.drone_site_T = None

        # 执行器映射
        self.actuator_names = [
            self.model.actuator(i).name for i in range(self.model.nu)
        ]

        # 数据锁
        self.data_lock = threading.Lock()

        # 启动仿真线程
        self.simulation_thread = threading.Thread(
            target=self._run_simulation, daemon=True
        )
        self.simulation_thread.start()

        logger.info("MuJoCo系统已初始化")

    def _get_camera_id(self):
        """获取相机ID"""
        try:
            self.drone_site_id = self.model.site("drone_site").id
            return mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_CAMERA, self.camera_name
            )
        except:
            logger.warning(f"未找到相机 {self.camera_name}")
            return None

    def _run_simulation(self):
        """运行仿真主循环"""
        with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
            viewer.cam.distance = 3.0
            viewer.cam.lookat[:] = [0.0, 0.0, 0.5]
            viewer.cam.elevation = -20
            viewer.cam.azimuth = 180

            while viewer.is_running() and self.is_running:
                with self.data_lock:
                    mujoco.mj_step(self.model, self.data)
                viewer.sync()
                time.sleep(self.model.opt.timestep)

    def get_camera_transform(self):
        """获取相机变换矩阵"""
        if self.camera_id is None:
            return None

        with self.data_lock:
            cam_pos = self.data.cam_xpos[self.camera_id].copy()
            cam_rot = self.data.cam_xmat[self.camera_id].reshape(3, 3).copy()

            position = self.data.site_xpos[self.drone_site_id].copy()
            rotation_matrix = (
                self.data.site_xmat[self.drone_site_id].reshape(3, 3).copy()
            )
            transform = np.eye(4)
            transform[:3, :3] = rotation_matrix
            transform[:3, 3] = position
            self.drone_site_T = transform

        transform = np.eye(4)
        transform[:3, :3] = cam_rot
        transform[:3, 3] = cam_pos

        return transform

    def convert_obj_pose2world(self, obj_pose_on_cam):
        logger.info(f"转换物体姿态: {obj_pose_on_cam}")
        obj_pose_on_cam = np.array(obj_pose_on_cam).reshape(4, 4)
        camera_pose_on_world = self.get_camera_transform()
        drone_on_wolrd = self.drone_site_T
        transform_matrix = np.eye(4)
        transform_matrix = obj_pose_on_cam.T @ camera_pose_on_world.T @ drone_on_wolrd
        obj_pose_on_world = camera_pose_on_world @ obj_pose_on_cam @ transform_matrix
        return drone_on_wolrd.tolist(), obj_pose_on_world.tolist()

    def update_joints(self, joint_commands: Dict[str, float]):
        """更新关节位置"""
        with self.data_lock:
            for joint_name, value in joint_commands.items():
                if joint_name in self.actuator_names:
                    actuator_id = self.actuator_names.index(joint_name)
                    self.data.ctrl[actuator_id] = value

    def handle_message(self, message: Dict[str, Any]):
        """处理消息"""
        msg_type = message.get("type")
        data = message.get("data", {})

        if msg_type == MessageType.UPDATE_CAMERA and self.state == SystemState.IDLE:
            self.state = SystemState.UPDATING_CAMERA

        elif (
            msg_type == MessageType.CONVERT_OBJ_POSE and self.state == SystemState.IDLE
        ):
            self.state = SystemState.CONVERTING_OBJ_POSE
            self.obj_pose_on_cam = data

        elif msg_type == MessageType.EXECUTE_MOTION and self.state == SystemState.IDLE:
            self.state = SystemState.EXECUTING_MOTION
            self.joint_commands = data

    def update(self):
        """更新逻辑"""
        if self.state == SystemState.UPDATING_CAMERA:
            transform = self.get_camera_transform()

            success = transform is not None
            response_data = {
                "success": success,
                "transform_matrix": transform.tolist() if success else None,
            }

            self.send_response(MessageType.CAMERA_UPDATED, response_data)
            self.state = SystemState.IDLE

        elif self.state == SystemState.CONVERTING_OBJ_POSE:
            if self.obj_pose_on_cam:
                obj_pose_on_cam = self.obj_pose_on_cam["obj_pose_on_cam"]
                obj_pose_on_wolrd, _ = self.convert_obj_pose2world(obj_pose_on_cam)
                response_data = {"success": True, "object_pose": obj_pose_on_wolrd}
                self.send_response(MessageType.CONVERT_COMPLETED, response_data)
                self.state = SystemState.IDLE

        elif self.state == SystemState.EXECUTING_MOTION:
            if hasattr(self, "joint_commands") and self.joint_commands:
                self.update_joints(self.joint_commands)
                self.state = SystemState.IDLE


if __name__ == "__main__":
    system = MuJoCoSystem()
    system.run()
