import blenderproc as bproc
import numpy as np
import mathutils
from pathlib import Path
import os
import trimesh
import socket
import json
import threading
import time
import imageio


class BlenderProcRenderer:
    def __init__(self, width=640, height=480, output_dir="./drone_picture"):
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
            output_dir=str(self.output_dir),
            file_prefix="depth_",
            output_key="depth",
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
        try:
            # 获取相机位置和旋转矩阵
            position = np.array(camera_data["position"])
            rotation_matrix = np.array(camera_data["rotation_matrix"])

            # MuJoCo和Blender的坐标系可能不同，需要进行转换
            # 这里可能需要根据具体情况调整坐标转换

            # 构造4x4变换矩阵
            transform_matrix = np.eye(4)
            transform_matrix[:3, :3] = rotation_matrix
            transform_matrix[:3, 3] = position

            # 设置相机位置
            bproc.camera.add_camera_pose(transform_matrix, frame=1)

            print(
                f"Camera pose set: position={position}, frame_id={camera_data.get('frame_id', 'unknown')}"
            )

            return True

        except Exception as e:
            print(f"Error setting camera pose: {e}")
            return False

    def render_frame(self, frame_name="frame"):
        """渲染当前帧"""
        try:
            # 渲染
            data = bproc.renderer.render()
            print("#" * 50)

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
                        * (
                            (depth_mm - depth_mm.min())
                            / (depth_mm.max() - depth_mm.min())
                        )
                    )
                ).astype(np.uint16)

                depth_path = self.depth_dir / f"{frame_name}.png"
                imageio.imwrite(str(depth_path), depth_mm)

                print(f"Rendered frame saved:")
                print(f"  RGB: {rgb_path}")
                print(f"  Depth: {depth_path}")
                print(f"  Depth range: {depth_mm.min()}-{depth_mm.max()}mm")
            else:
                print(f"RGB frame saved: {rgb_path}")

            return data

        except Exception as e:
            print(f"Error rendering frame: {e}")
            return None

    def udp_receiver(self, port=12346):
        """UDP接收线程"""
        try:
            self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp_socket.bind(("0.0.0.0", port))
            self.udp_socket.settimeout(1.0)  # 设置超时以便能够检查is_running

            print(f"UDP receiver started on port {port}")

            while self.is_running:
                try:
                    message, address = self.udp_socket.recvfrom(4096)
                    data_str = message.decode("utf-8")

                    # 解析JSON数据
                    camera_data = json.loads(data_str)

                    print(
                        f"Received camera data from {address}: frame_id={camera_data.get('frame_id', 'unknown')}"
                    )

                    # 处理相机数据
                    if camera_data.get("type") == "camera_pose":
                        self.process_camera_pose(camera_data)

                except socket.timeout:
                    continue  # 超时继续循环检查is_running
                except Exception as e:
                    print(f"Error receiving UDP data: {e}")

        except Exception as e:
            print(f"Error starting UDP receiver: {e}")
        finally:
            if self.udp_socket:
                self.udp_socket.close()
                print("UDP receiver closed")

    def process_camera_pose(self, camera_data):
        """处理接收到的相机位置数据"""
        try:

            # 设置新的相机位置
            if self.set_camera_pose_from_mujoco(camera_data):
                # 渲染帧
                self.frame_counter += 1
                frame_name = f"{self.frame_counter:04d}"
                self.render_frame(frame_name)

                # 写入HDF5文件
                # try:
                #     data = bproc.renderer.render()
                #     if data:
                #         hdf5_path = self.output_dir / f"{frame_name}.hdf5"
                #         bproc.writer.write_hdf5(str(hdf5_path), data)
                #         print(f"HDF5 file saved: {hdf5_path}")
                # except Exception as e:
                #     print(f"Error saving HDF5 file: {e}")

        except Exception as e:
            print(f"Error processing camera pose: {e}")

    def start_udp_receiver(self, port=12346):
        """启动UDP接收线程"""
        self.udp_thread = threading.Thread(
            target=self.udp_receiver, args=(port,), daemon=True
        )
        self.udp_thread.start()
        print(f"UDP receiver thread started on port {port}")

    def stop(self):
        """停止渲染器"""
        self.is_running = False

        if self.udp_thread:
            self.udp_thread.join(timeout=2.0)

        if self.udp_socket:
            self.udp_socket.close()

        print("BlenderProc renderer stopped")


def main():
    """主函数"""
    # 创建渲染器
    renderer = BlenderProcRenderer(width=640, height=480, output_dir="./drone_picture")

    # 启动UDP接收
    renderer.start_udp_receiver(port=12346)

    try:
        print("BlenderProc is running and waiting for camera poses...")
        print("Press Ctrl+C to stop")

        # 保持主线程运行
        while True:
            time.sleep(1)

    except KeyboardInterrupt:
        print("\nStopping BlenderProc...")
        renderer.stop()
        print("BlenderProc stopped")


if __name__ == "__main__":
    main()
