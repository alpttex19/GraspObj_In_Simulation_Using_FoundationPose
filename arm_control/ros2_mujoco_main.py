#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, TransformStamped
import tf2_ros

import mujoco
import mujoco.viewer
import time
import threading
import numpy as np
import cv2
import os
from datetime import datetime


class MuJoCoSimulationNode(Node):
    def __init__(self):
        super().__init__("mujoco_simulation")

        # Initialize MuJoCo
        self.model = mujoco.MjModel.from_xml_path("main.xml")
        self.data = mujoco.MjData(self.model)
        self.data_lock = threading.Lock()

        # Get actuator names
        self.actuator_names = [
            self.model.actuator(i).name for i in range(self.model.nu)
        ]

        # Camera setup
        self.camera_name = "eye"
        self.camera_id = None
        self.HEIGHT = 480
        self.WIDTH = 640
        self.SIMULATION_SPEED_FACTOR = 5.0

        try:
            self.camera_id = mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_CAMERA, self.camera_name
            )
            self.get_logger().info(
                f'Found camera "{self.camera_name}" with ID: {self.camera_id}'
            )
        except:
            self.get_logger().warning(f'Camera "{self.camera_name}" not found in model')

        # ROS2 Publishers
        self.camera_pose_pub = self.create_publisher(PoseStamped, "/camera/pose", 10)

        # ROS2 Subscribers
        self.joint_sub = self.create_subscription(
            JointState, "/joint_commands", self.joint_command_callback, 10
        )

        # TF2 broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Create image save folder
        self.save_folder = self.create_image_folder()

        # Calculate and publish camera intrinsics
        self.setup_camera_intrinsics()

        # Timers
        self.create_timer(3.0, self.publish_camera_pose)  # 每3秒发布一次相机位姿
        self.create_timer(3.0, self.save_camera_image)  # 每3秒保存一次图片

        # Simulation variables
        self.is_running = True
        self.frame_count = 0

        self.get_logger().info("MuJoCo Simulation Node initialized")

    def create_image_folder(self):
        """创建保存图像的文件夹"""
        folder_name = "drone_picture"
        if not os.path.exists(folder_name):
            os.makedirs(folder_name)

        rgb_folder = os.path.join(folder_name, "mj_rgb")
        if not os.path.exists(rgb_folder):
            os.makedirs(rgb_folder)

        return rgb_folder

    def setup_camera_intrinsics(self):
        """设置相机内参"""
        if self.camera_id is None:
            return

        fovy_deg = self.model.camera(self.camera_id).fovy
        fovy_rad = np.radians(fovy_deg)

        fy = float(self.HEIGHT / (2 * np.tan(fovy_rad / 2)))
        fx = fy
        cx = float(self.WIDTH) / 2.0
        cy = float(self.HEIGHT) / 2.0

        self.K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])

        # 保存内参矩阵
        intrinsics_file = os.path.join(self.save_folder, "../cam_K.txt")
        with open(intrinsics_file, "w") as f:
            f.write(f"{self.K[0, 0]:.18e} {self.K[0, 1]:.18e} {self.K[0, 2]:.18e}\n")
            f.write(f"{self.K[1, 0]:.18e} {self.K[1, 1]:.18e} {self.K[1, 2]:.18e}\n")
            f.write(f"{self.K[2, 0]:.18e} {self.K[2, 1]:.18e} {self.K[2, 2]:.18e}\n")

        self.get_logger().info(f"Camera intrinsics saved to: {intrinsics_file}")

    def joint_command_callback(self, msg):
        """处理关节命令"""
        with self.data_lock:
            for i, joint_name in enumerate(msg.name):
                if joint_name in self.actuator_names:
                    actuator_id = self.actuator_names.index(joint_name)
                    self.data.ctrl[actuator_id] = msg.position[i]

    def save_camera_image(self):
        """保存相机图像"""
        if self.camera_id is None:
            return

        try:
            with self.data_lock:
                # 创建渲染器
                renderer = mujoco.Renderer(
                    self.model, height=self.HEIGHT, width=self.WIDTH
                )

                # 渲染相机视图
                renderer.update_scene(self.data, camera=self.camera_name)
                pixels = renderer.render()

                # 转换为OpenCV格式 (BGR)
                image_bgr = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)

            # 保存图像
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
            filename = (
                f"{self.save_folder}/frame_{self.frame_count:06d}_{timestamp}.jpg"
            )
            cv2.imwrite(filename, image_bgr)

            self.frame_count += 1
            self.get_logger().info(f"Saved image: {filename}")

        except Exception as e:
            self.get_logger().error(f"Error saving image: {e}")

    def publish_camera_pose(self):
        """发布相机位姿"""
        if self.camera_id is None:
            return

        try:
            with self.data_lock:
                # 获取相机位置和旋转矩阵
                cam_pos = self.data.cam_xpos[self.camera_id].copy()
                cam_rot_mat = self.data.cam_xmat[self.camera_id].reshape(3, 3).copy()

            # 发布PoseStamped消息
            pose_msg = PoseStamped()
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = "world"

            pose_msg.pose.position.x = float(cam_pos[0])
            pose_msg.pose.position.y = float(cam_pos[1])
            pose_msg.pose.position.z = float(cam_pos[2])

            # 将旋转矩阵转换为四元数
            from scipy.spatial.transform import Rotation

            r = Rotation.from_matrix(cam_rot_mat)
            quat = r.as_quat()  # [x, y, z, w]

            pose_msg.pose.orientation.x = quat[0]
            pose_msg.pose.orientation.y = quat[1]
            pose_msg.pose.orientation.z = quat[2]
            pose_msg.pose.orientation.w = quat[3]

            self.camera_pose_pub.publish(pose_msg)

            # 发布TF变换
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = "world"
            t.child_frame_id = "camera_link"

            t.transform.translation.x = float(cam_pos[0])
            t.transform.translation.y = float(cam_pos[1])
            t.transform.translation.z = float(cam_pos[2])

            t.transform.rotation.x = quat[0]
            t.transform.rotation.y = quat[1]
            t.transform.rotation.z = quat[2]
            t.transform.rotation.w = quat[3]

            self.tf_broadcaster.sendTransform(t)

        except Exception as e:
            self.get_logger().error(f"Error publishing camera pose: {e}")

    def publish_camera_data(self):
        """发布相机位姿"""
        self.publish_camera_pose()

    def start_simulation(self):
        """启动仿真"""

        def simulation_loop():
            # Launch the viewer
            with mujoco.viewer.launch_passive(self.model, self.data) as viewer:
                # Set camera
                viewer.cam.distance = 3.0
                viewer.cam.lookat[0] = 0.0
                viewer.cam.lookat[1] = 0.0
                viewer.cam.lookat[2] = 0.5
                viewer.cam.elevation = -20
                viewer.cam.azimuth = 180

                # Run the simulation
                while viewer.is_running() and self.is_running:
                    step_start = self.data.time

                    # Step the simulation
                    with self.data_lock:
                        mujoco.mj_step(self.model, self.data)

                    # Update the viewer
                    viewer.sync()

                    # Control the simulation speed
                    time_until_next_step = (
                        self.model.opt.timestep - (self.data.time - step_start)
                    ) / self.SIMULATION_SPEED_FACTOR
                    if time_until_next_step > 0:
                        time.sleep(time_until_next_step)

            self.is_running = False

        # 在单独线程中运行仿真
        self.simulation_thread = threading.Thread(target=simulation_loop, daemon=True)
        self.simulation_thread.start()

    def shutdown(self):
        """关闭节点"""
        self.is_running = False
        if hasattr(self, "simulation_thread"):
            self.simulation_thread.join(timeout=2.0)
        self.get_logger().info("MuJoCo Simulation Node shutdown")


def main(args=None):
    rclpy.init(args=args)

    node = MuJoCoSimulationNode()

    try:
        # 启动仿真
        node.start_simulation()

        # 运行ROS节点
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
