#!/usr/bin/env python3


import blenderproc as bproc

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import numpy as np
import mathutils
from pathlib import Path
import os
import trimesh
import imageio
import threading


class BlenderProcRendererNode(Node):
    def __init__(self):
        super().__init__("blenderproc_renderer")

        # 参数设置
        self.fovy_deg = 72.5376526571421  # 相机的垂直视场角
        self.width = 640
        self.height = 480
        self.output_dir = Path("./drone_picture")
        self.rgb_dir = self.output_dir / "rgb"
        self.depth_dir = self.output_dir / "depth"

        # 创建输出目录
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.rgb_dir.mkdir(parents=True, exist_ok=True)
        self.depth_dir.mkdir(parents=True, exist_ok=True)

        self.frame_counter = 0

        # 初始化BlenderProc
        self.setup_blenderproc()

        # ROS2 Subscribers
        self.camera_pose_sub = self.create_subscription(
            PoseStamped, "/camera/pose", self.camera_pose_callback, 10
        )

        self.get_logger().info("BlenderProc Renderer Node initialized")
        self.get_logger().info(f"Output directory: {self.output_dir}")

    def setup_blenderproc(self):
        """设置BlenderProc"""
        try:
            # 初始化BlenderProc
            bproc.init()

            # 加载场景
            self.setup_scene()

            # 设置渲染器
            self.setup_renderer()

            self.get_logger().info("BlenderProc setup completed")

        except Exception as e:
            self.get_logger().error(f"Error setting up BlenderProc: {e}")

    def setup_scene(self):
        """设置场景"""
        try:
            # 加载Blender场景文件
            bproc.loader.load_blend("scene_1.blend")

            # 创建点光源
            self.setup_lights()

            self.get_logger().info("Scene setup completed")

        except Exception as e:
            self.get_logger().error(f"Error setting up scene: {e}")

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

        self.get_logger().info("Lights setup completed")

    def setup_renderer(self):
        """设置渲染器"""
        # 设置相机分辨率
        bproc.camera.set_resolution(self.width, self.height)

        # 设置相机内参
        self.setup_camera_intrinsics()

        # 启用深度输出
        bproc.renderer.enable_depth_output(
            activate_antialiasing=True,
            output_dir=str(self.output_dir),
            file_prefix="depth_",
            output_key="depth",
            antialiasing_distance_max=10.0,
            convert_to_distance=True,
        )

        self.get_logger().info("Renderer setup completed")

    def setup_camera_intrinsics(self):
        """设置相机内参"""
        fovy_rad = np.radians(self.fovy_deg)
        fy = float(self.height / (2 * np.tan(fovy_rad / 2)))
        fx = fy
        cx = self.width / 2.0
        cy = self.height / 2.0
        K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float32)
        bproc.camera.set_intrinsics_from_K_matrix(K, self.width, self.height)

        self.get_logger().info("Camera intrinsics setup completed")

    def camera_pose_callback(self, msg):
        """处理相机位姿消息"""
        try:
            # 从ROS消息中提取位置和方向
            position = np.array(
                [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
            )

            # 从四元数转换为旋转矩阵
            from scipy.spatial.transform import Rotation

            quat = [
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ]
            rotation_matrix = Rotation.from_quat(quat).as_matrix()

            # 设置相机位姿
            if self.set_camera_pose_from_transform(position, rotation_matrix):
                # 渲染帧
                self.render_and_save_frame()

        except Exception as e:
            self.get_logger().error(f"Error processing camera pose: {e}")

    def set_camera_pose_from_transform(self, position, rotation_matrix):
        """根据位置和旋转矩阵设置相机位姿"""
        try:
            # 构造4x4变换矩阵
            transform_matrix = np.eye(4)
            transform_matrix[:3, :3] = rotation_matrix
            transform_matrix[:3, 3] = position

            # 设置相机位置
            bproc.camera.add_camera_pose(transform_matrix, frame=1)

            self.get_logger().debug(f"Camera pose set: position={position}")
            return True

        except Exception as e:
            self.get_logger().error(f"Error setting camera pose: {e}")
            return False

    def render_and_save_frame(self):
        """渲染当前帧并保存"""
        try:
            # 渲染
            data = bproc.renderer.render()

            if not data or "colors" not in data or len(data["colors"]) == 0:
                self.get_logger().warning("No render data available")
                return

            rgb = data["colors"][0]
            depth = data["depth"][0] if "depth" in data else None

            # 保存图像文件
            self.frame_counter += 1
            frame_name = f"{self.frame_counter:04d}"

            # 保存RGB图像
            rgb_path = self.rgb_dir / f"{frame_name}.png"
            imageio.imwrite(str(rgb_path), rgb)

            # 处理深度图像
            if depth is not None:
                # 转换深度为毫米
                depth_mm = (depth * 1000.0).astype(np.uint16)
                depth_mm = np.clip(depth_mm, 0, 65535)

                depth_mm = (
                    2000
                    - (
                        2000
                        * (
                            (depth_mm - depth_mm.min())
                            / (depth_mm.max() - depth_mm.min())
                        )
                    )
                ).astype(np.uint16)

                # 保存深度图像
                depth_path = self.depth_dir / f"{frame_name}.png"
                imageio.imwrite(str(depth_path), depth_mm)

                self.get_logger().info(f"Rendered frame {self.frame_counter}:")
                self.get_logger().info(f"  RGB: {rgb_path}")
                self.get_logger().info(f"  Depth: {depth_path}")
                self.get_logger().info(
                    f"  Depth range: {depth_mm.min()}-{depth_mm.max()}mm"
                )
            else:
                self.get_logger().info(
                    f"RGB frame {self.frame_counter} saved: {rgb_path}"
                )

        except Exception as e:
            self.get_logger().error(f"Error rendering frame: {e}")


def main(args=None):
    """主函数"""
    rclpy.init(args=args)

    renderer_node = BlenderProcRendererNode()

    try:
        rclpy.spin(renderer_node)

    except KeyboardInterrupt:
        renderer_node.get_logger().info("Shutting down BlenderProc Renderer...")
    finally:
        renderer_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
