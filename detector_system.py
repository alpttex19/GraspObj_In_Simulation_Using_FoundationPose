#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
集成FoundationPose的检测系统
"""

import time
import numpy as np
import os
import cv2
import trimesh
import imageio
import logging
from typing import Dict, Any, Optional
from arm_control.base import SubSystemBase, MessageType, SystemState, logger

# 导入FoundationPose相关模块
try:
    from estimater import *
    from datareader import *
    import argparse

    # 假设这些是FoundationPose的依赖
    import open3d as o3d

    # import nvdiffrast.torch as dr  # 如果使用GPU渲染
except ImportError as e:
    logger.error(f"无法导入FoundationPose依赖: {e}")
    logger.error("请确保已正确安装FoundationPose及其依赖项")


class FoundationPoseDetector:
    """FoundationPose检测器封装"""

    def __init__(self, mesh_file: str, debug_dir: str = "./debug", debug: int = 1):
        """
        初始化FoundationPose检测器

        Args:
            mesh_file: 目标物体的3D模型文件路径
            debug_dir: 调试输出目录
            debug: 调试级别
        """
        self.mesh_file = mesh_file
        self.debug_dir = debug_dir
        self.debug = debug
        self.initialized = False

        # 初始化FoundationPose
        self._initialize_foundation_pose()

    def _initialize_foundation_pose(self):
        """初始化FoundationPose组件"""
        try:
            # 设置日志格式和随机种子
            set_logging_format()
            set_seed(0)

            # 加载3D模型
            if not os.path.exists(self.mesh_file):
                raise FileNotFoundError(f"模型文件不存在: {self.mesh_file}")

            self.mesh = trimesh.load(self.mesh_file, force="mesh")

            # 创建调试目录
            os.makedirs(self.debug_dir, exist_ok=True)
            os.system(
                f"rm -rf {self.debug_dir}/* && mkdir -p {self.debug_dir}/track_vis {self.debug_dir}/ob_in_cam"
            )

            # 计算物体边界框
            self.to_origin, extents = trimesh.bounds.oriented_bounds(self.mesh)
            self.bbox = np.stack([-extents / 2, extents / 2], axis=0).reshape(2, 3)

            # 初始化FoundationPose组件
            self.scorer = ScorePredictor()
            self.refiner = PoseRefinePredictor()
            # self.glctx = dr.RasterizeCudaContext()  # 如果使用GPU
            self.glctx = None  # 如果不使用GPU渲染

            # 创建FoundationPose估计器
            self.est = FoundationPose(
                model_pts=self.mesh.vertices,
                model_normals=self.mesh.vertex_normals,
                mesh=self.mesh,
                scorer=self.scorer,
                refiner=self.refiner,
                debug_dir=self.debug_dir,
                debug=self.debug,
                glctx=self.glctx,
            )

            self.initialized = True
            self.is_first_frame = True
            logger.info("FoundationPose检测器初始化完成")

        except Exception as e:
            logger.error(f"FoundationPose初始化失败: {e}")
            self.initialized = False
            raise

    def detect_pose(
        self,
        rgb_image: np.ndarray,
        depth_image: np.ndarray,
        camera_matrix: np.ndarray,
        mask: Optional[np.ndarray] = None,
        est_refine_iter: int = 5,
        track_refine_iter: int = 2,
    ) -> Dict[str, Any]:
        """
        检测物体6D姿态

        Args:
            rgb_image: RGB图像 (H, W, 3)
            depth_image: 深度图像 (H, W)
            camera_matrix: 相机内参矩阵 (3, 3)
            mask: 物体掩码 (H, W), 仅在第一帧需要
            est_refine_iter: 初始估计迭代次数
            track_refine_iter: 跟踪迭代次数

        Returns:
            检测结果字典
        """
        if not self.initialized:
            return {"success": False, "error": "检测器未初始化"}

        try:
            if self.is_first_frame:
                # 第一帧需要物体掩码进行注册
                if mask is None:
                    # 如果没有提供掩码，创建一个默认掩码
                    # 实际应用中应该通过分割算法获取
                    mask = np.ones((rgb_image.shape[0], rgb_image.shape[1]), dtype=bool)
                    logger.warning("未提供物体掩码，使用默认掩码")

                # 注册物体
                pose = self.est.register(
                    K=camera_matrix,
                    rgb=rgb_image,
                    depth=depth_image,
                    ob_mask=mask.astype(bool),
                    iteration=est_refine_iter,
                )

                self.is_first_frame = False

                # 保存调试信息
                if self.debug >= 3:
                    self._save_debug_info(rgb_image, depth_image, camera_matrix, pose)

            else:
                # 后续帧进行跟踪
                pose = self.est.track_one(
                    rgb=rgb_image,
                    depth=depth_image,
                    K=camera_matrix,
                    iteration=track_refine_iter,
                )

            # 保存姿态结果
            timestamp = int(time.time() * 1000)
            os.makedirs(f"{self.debug_dir}/ob_in_cam", exist_ok=True)
            np.savetxt(
                f"{self.debug_dir}/ob_in_cam/{timestamp}.txt", pose.reshape(4, 4)
            )

            # 可视化结果
            if self.debug >= 1:
                vis_image = self._visualize_pose(rgb_image, camera_matrix, pose)
                if self.debug >= 2:
                    os.makedirs(f"{self.debug_dir}/track_vis", exist_ok=True)
                    imageio.imwrite(
                        f"{self.debug_dir}/track_vis/{timestamp}.png", vis_image
                    )

            # 计算置信度（这里使用简单的启发式方法）
            confidence = self._calculate_confidence(pose)

            return {
                "success": True,
                "obj_pose_on_cam": pose.tolist(),
                "confidence": confidence,
                "object_class": "detected_object",
                "timestamp": timestamp,
            }

        except Exception as e:
            logger.error(f"姿态检测失败: {e}")
            return {"success": False, "error": str(e)}

    def _save_debug_info(
        self,
        rgb_image: np.ndarray,
        depth_image: np.ndarray,
        camera_matrix: np.ndarray,
        pose: np.ndarray,
    ):
        """保存调试信息"""
        try:
            # 保存变换后的模型
            m = self.mesh.copy()
            m.apply_transform(pose)
            m.export(f"{self.debug_dir}/model_tf.obj")

            # 保存点云
            xyz_map = depth2xyzmap(depth_image, camera_matrix)
            valid = depth_image >= 0.001
            pcd = toOpen3dCloud(xyz_map[valid], rgb_image[valid])
            o3d.io.write_point_cloud(f"{self.debug_dir}/scene_complete.ply", pcd)

        except Exception as e:
            logger.warning(f"保存调试信息失败: {e}")

    def _visualize_pose(
        self, rgb_image: np.ndarray, camera_matrix: np.ndarray, pose: np.ndarray
    ) -> np.ndarray:
        """可视化检测到的姿态"""
        try:
            center_pose = pose @ np.linalg.inv(self.to_origin)

            # 绘制3D边界框
            vis = draw_posed_3d_box(
                camera_matrix, img=rgb_image, ob_in_cam=center_pose, bbox=self.bbox
            )

            # 绘制坐标轴
            vis = draw_xyz_axis(
                vis,
                ob_in_cam=center_pose,
                scale=0.1,
                K=camera_matrix,
                thickness=3,
                transparency=0,
                is_input_rgb=True,
            )

            return vis

        except Exception as e:
            logger.warning(f"可视化失败: {e}")
            return rgb_image

    def _calculate_confidence(self, pose: np.ndarray) -> float:
        """计算检测置信度"""
        # 这里使用简单的启发式方法
        # 实际应用中可能需要更复杂的置信度计算
        try:
            # 检查姿态矩阵的有效性
            if not np.allclose(np.linalg.det(pose[:3, :3]), 1.0, atol=0.1):
                return 0.5  # 旋转矩阵不正交

            # 检查平移的合理性
            translation = pose[:3, 3]
            if np.linalg.norm(translation) > 2.0:  # 距离过远
                return 0.6

            return 0.9  # 默认高置信度

        except Exception:
            return 0.5

    def reset(self):
        """重置检测器状态"""
        self.is_first_frame = True
        logger.info("检测器状态已重置")


class DetectorSystem(SubSystemBase):
    """集成FoundationPose的目标检测系统"""

    def __init__(self, mesh_file: str = None, debug_dir: str = "./debug"):
        super().__init__("detector", 12348)

        # 配置参数
        self.mesh_file = mesh_file
        self.debug_dir = debug_dir
        self.est_refine_iter = 5
        self.track_refine_iter = 2
        self.debug_level = 1

        # 初始化FoundationPose检测器
        self.foundation_pose_detector = None
        if mesh_file and os.path.exists(mesh_file):
            try:
                self.foundation_pose_detector = FoundationPoseDetector(
                    mesh_file=mesh_file, debug_dir=debug_dir, debug=self.debug_level
                )
                logger.info("FoundationPose检测器已初始化")
            except Exception as e:
                logger.error(f"FoundationPose检测器初始化失败: {e}")
                self.foundation_pose_detector = None

        logger.info("检测系统已初始化")

    def _load_image_data(self, image_path: str) -> Dict[str, Any]:
        """加载图像数据"""
        try:
            # 这里需要根据实际的数据格式进行调整
            # 假设image_path是一个目录，包含RGB图像、深度图像等

            if os.path.isfile(image_path):
                # 如果是单个图像文件
                rgb_image = cv2.imread(image_path)
                if rgb_image is None:
                    raise ValueError(f"无法加载图像: {image_path}")
                rgb_image = cv2.cvtColor(rgb_image, cv2.COLOR_BGR2RGB)

                # 创建模拟深度图和相机参数
                h, w = rgb_image.shape[:2]
                depth_image = np.ones((h, w), dtype=np.float32) * 0.5  # 模拟深度
                camera_matrix = np.array(
                    [[800, 0, w / 2], [0, 800, h / 2], [0, 0, 1]], dtype=np.float32
                )

                return {
                    "rgb": rgb_image,
                    "depth": depth_image,
                    "camera_matrix": camera_matrix,
                    "mask": None,
                }

            elif os.path.isdir(image_path):
                # 如果是目录，尝试加载多个文件
                # 这里需要根据实际的文件结构进行调整
                reader = YcbineoatReader(
                    video_dir=image_path, shorter_side=None, zfar=np.inf
                )

                # 获取第一帧数据
                rgb_image = reader.get_color(0)
                depth_image = reader.get_depth(0)
                camera_matrix = reader.K
                mask = reader.get_mask(0) if hasattr(reader, "get_mask") else None

                return {
                    "rgb": rgb_image,
                    "depth": depth_image,
                    "camera_matrix": camera_matrix,
                    "mask": mask,
                }

            else:
                raise ValueError(f"无效的图像路径: {image_path}")

        except Exception as e:
            logger.error(f"加载图像数据失败: {e}")
            raise

    def detect_object(self, image_path: str) -> Dict[str, Any]:
        """检测物体位置"""
        try:
            # 加载图像数据
            image_data = self._load_image_data(image_path)

            if (
                self.foundation_pose_detector
                and self.foundation_pose_detector.initialized
            ):
                # 使用FoundationPose进行检测
                result = self.foundation_pose_detector.detect_pose(
                    rgb_image=image_data["rgb"],
                    depth_image=image_data["depth"],
                    camera_matrix=image_data["camera_matrix"],
                    mask=image_data["mask"],
                    est_refine_iter=self.est_refine_iter,
                    track_refine_iter=self.track_refine_iter,
                )

                return result

            else:
                # 如果FoundationPose不可用，使用模拟检测
                logger.warning("FoundationPose不可用，使用模拟检测")
                time.sleep(2.0)  # 模拟检测时间

                object_transform = np.array(
                    [
                        [1, 0, 0, -0.20],
                        [0, 1.0, 0, 0.67],
                        [0, 0, 1, 0.74],
                        [0.0, 0.0, 0.0, 1.0],
                    ]
                )

                return {
                    "success": True,
                    "obj_pose_on_cam": object_transform.tolist(),
                    "confidence": 0.95,
                    "object_class": "battery",
                }

        except Exception as e:
            logger.error(f"检测失败: {e}")
            return {"success": False, "error": str(e)}

    def handle_message(self, message: Dict[str, Any]):
        """处理消息"""
        msg_type = message.get("type")
        data = message.get("data", {})

        if msg_type == MessageType.DETECT_OBJECT and self.state == SystemState.IDLE:
            self.state = SystemState.DETECTING
            self.image_path = data.get("image_path")
            self.start_detection_time = time.time()

            # 更新检测参数
            self.est_refine_iter = data.get("est_refine_iter", self.est_refine_iter)
            self.track_refine_iter = data.get(
                "track_refine_iter", self.track_refine_iter
            )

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

            # 立即开始检测（不等待固定时间）
            logger.info("开始目标检测...")

            try:
                result = self.detect_object(self.image_path)

                if result["success"]:
                    logger.info(f"检测完成，置信度: {result['confidence']}")
                else:
                    logger.error(f"检测失败: {result.get('error', '未知错误')}")

                self.send_response(MessageType.DETECTION_COMPLETED, result)

            except Exception as e:
                logger.error(f"检测失败: {e}")
                self.send_response(
                    MessageType.DETECTION_COMPLETED,
                    {"success": False, "error": str(e)},
                )

            self.state = SystemState.IDLE

    def set_mesh_file(self, mesh_file: str):
        """设置3D模型文件"""
        if os.path.exists(mesh_file):
            self.mesh_file = mesh_file
            try:
                self.foundation_pose_detector = FoundationPoseDetector(
                    mesh_file=mesh_file,
                    debug_dir=self.debug_dir,
                    debug=self.debug_level,
                )
                logger.info(f"已更新3D模型文件: {mesh_file}")
            except Exception as e:
                logger.error(f"更新3D模型文件失败: {e}")
                self.foundation_pose_detector = None
        else:
            logger.error(f"3D模型文件不存在: {mesh_file}")

    def reset_detector(self):
        """重置检测器"""
        if self.foundation_pose_detector:
            self.foundation_pose_detector.reset()
            logger.info("检测器已重置")


if __name__ == "__main__":
    # 解析命令行参数
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mesh_file",
        type=str,
        default="./demo_data/drone_picture_2/mesh/planex3.obj",
        help="3D模型文件路径",
    )
    parser.add_argument("--debug_dir", type=str, default="./debug", help="调试输出目录")
    args = parser.parse_args()

    # 创建并运行检测系统
    system = DetectorSystem(mesh_file=args.mesh_file, debug_dir=args.debug_dir)
    system.run()
