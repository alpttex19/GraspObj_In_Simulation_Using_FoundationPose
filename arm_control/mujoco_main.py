from turtle import width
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

SIMULATION_SPEED_FACTOR = 5.0  # 2.0表示两倍速度，可以根据需要调整
HEIGHT = 480
WIDTH = 640  # 设置渲染图像的宽度和高度

data_lock = threading.Lock()  # 用于线程安全的数据访问


# 创建保存图像的文件夹
def create_image_folder():
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    folder_name = f"drone_picture"
    if not os.path.exists(folder_name):
        os.makedirs(folder_name)

    # 创建rgb子目录
    rgb_folder = os.path.join(folder_name, "mj_rgb")
    if not os.path.exists(rgb_folder):
        os.makedirs(rgb_folder)

    return rgb_folder


# 相机图像保存方法
def save_camera_image(model, data, camera_name, save_folder, frame_count):
    try:
        # 创建渲染器
        renderer = mujoco.Renderer(model, height=HEIGHT, width=WIDTH)

        # 渲染相机视图
        renderer.update_scene(data, camera=camera_name)
        pixels = renderer.render()

        # 转换为OpenCV格式 (BGR)
        # MuJoCo返回的是RGB格式，需要转换为BGR
        image_bgr = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)

        # 保存图像
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]  # 精确到毫秒
        filename = os.path.join(save_folder, f"frame_{frame_count:06d}_{timestamp}.jpg")
        cv2.imwrite(filename, image_bgr)

        print(f"Saved image: {filename}")

    except Exception as e:
        print(f"Error saving camera image: {e}")


def calculate_camera_intrinsics_from_mujoco(
    fovy_deg, image_width, image_height, save_folder=None
):
    """
    根据MuJoCo相机参数计算内参矩阵

    Args:
        fovy_deg: 垂直视野角度（度）
        image_width: 图像宽度（像素）
        image_height: 图像高度（像素）
        save_folder: 保存文件夹路径（可选）

    Returns:
        K: 3x3内参矩阵
    """
    # 转换为弧度
    fovy_rad = np.radians(fovy_deg)

    # 根据fovy计算焦距
    # fovy = 2 * arctan(image_height / (2 * fy))
    # 所以 fy = image_height / (2 * tan(fovy/2))
    fy = float(image_height / (2 * np.tan(fovy_rad / 2)))

    # MuJoCo假设像素是正方形的，所以fx = fy
    fx = fy

    # 主点通常在图像中心
    cx = float(image_width) / 2.0
    cy = float(image_height) / 2.0

    # 构造内参矩阵
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])

    # 保存内参矩阵
    if save_folder:
        intrinsics_file = os.path.join(save_folder, "cam_K.txt")
        with open(intrinsics_file, "w") as f:
            # 按指定格式保存内参矩阵
            f.write(f"{K[0, 0]:.18e} {K[0, 1]:.18e} {K[0, 2]:.18e}\n")
            f.write(f"{K[1, 0]:.18e} {K[1, 1]:.18e} {K[1, 2]:.18e}\n")
            f.write(f"{K[2, 0]:.18e} {K[2, 1]:.18e} {K[2, 2]:.18e}\n")
        print(f"Camera intrinsics saved to: {intrinsics_file}")

    return K, fx, fy, cx, cy


# UDP服务器方法
def udp_server(data, actuator_names, is_running_flag):
    udp_server_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_server_socket.bind(("0.0.0.0", 12345))
    print("UDP server is running on port 12345")

    try:
        while is_running_flag[0]:
            try:
                message, address = udp_server_socket.recvfrom(1024)
                data_str = message.decode("utf-8")
                ctrl_dict = eval(data_str)

                for key, value in ctrl_dict.items():
                    if key in actuator_names:
                        actuator_id = actuator_names.index(key)
                        data.ctrl[actuator_id] = value

            except Exception as e:
                print(f"Error handling UDP data: {e}")

    finally:
        udp_server_socket.close()
        print("UDP server closed")


# 发送相机位置到BlenderProc
def send_camera_pose_to_blender(
    model, data, camera_name, blender_address=("localhost", 12346)
):
    """
    发送相机位置和姿态到BlenderProc
    """
    try:
        # 获取相机ID
        with data_lock:
            camera_id = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name
            )

            # 获取相机在世界坐标系中的位置和旋转矩阵
            cam_pos = data.cam_xpos[camera_id].copy()
            cam_rot_mat = data.cam_xmat[camera_id].reshape(3, 3).copy()

        # 构造4x4变换矩阵
        transform_matrix = np.eye(4)
        transform_matrix[:3, :3] = cam_rot_mat
        transform_matrix[:3, 3] = cam_pos

        # 准备发送的数据
        camera_data = {
            "type": "camera_pose",
            "position": cam_pos.tolist(),
            "rotation_matrix": cam_rot_mat.tolist(),
            "transform_matrix": transform_matrix.tolist(),
            "timestamp": time.time(),
            "frame_id": int(data.time * 100),  # 用时间作为帧ID
        }

        # 发送UDP数据
        udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        message = json.dumps(camera_data)
        udp_socket.sendto(message.encode("utf-8"), blender_address)
        udp_socket.close()

        print(
            f"Sent camera pose to BlenderProc: pos={cam_pos}, frame_id={camera_data['frame_id']}"
        )

    except Exception as e:
        print(f"Error sending camera pose to BlenderProc: {e}")


# 相机位置发送线程
def camera_pose_sender_thread(model, data, camera_name, is_running_flag):
    """
    每3秒发送一次相机位置到BlenderProc
    """
    last_send_time = time.time()

    while is_running_flag[0]:
        current_time = time.time()

        # 每3秒发送一次
        if current_time - last_send_time >= 3.0:
            send_camera_pose_to_blender(model, data, camera_name)
            last_send_time = current_time

        time.sleep(0.1)  # 减少CPU使用率


# 相机图像捕获线程
def camera_capture_thread(model, data, camera_name, save_folder, is_running_flag):
    frame_count = 0
    last_capture_time = time.time()

    while is_running_flag[0]:
        current_time = time.time()

        # 每秒保存一帧
        if current_time - last_capture_time >= 3.0:
            save_camera_image(model, data, camera_name, save_folder, frame_count)
            frame_count += 1
            last_capture_time = current_time

        time.sleep(0.1)  # 减少CPU使用率


# 主程序
def main():
    # Load the model
    model = mujoco.MjModel.from_xml_path("./jaka_description_mj/main.xml")
    data = mujoco.MjData(model)

    # 获取执行器名称
    actuator_names = [model.actuator(i).name for i in range(model.nu)]

    # 查找相机
    camera_name = "eye"  # 这应该与XML中定义的相机名称匹配
    camera_id = None

    try:
        camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
        print(f"Found camera '{camera_name}' with ID: {camera_id}")
    except:
        print(f"Warning: Camera '{camera_name}' not found in model")
        print("Available cameras:")
        for i in range(model.ncam):
            cam_name = model.camera(i).name
            if cam_name:
                print(f"  - {cam_name}")

    # 创建图像保存文件夹
    save_folder = create_image_folder()
    print(f"Images will be saved to: {save_folder}")
    K, fx, fy, cx, cy = calculate_camera_intrinsics_from_mujoco(
        model.camera(camera_id).fovy,
        image_width=WIDTH,
        image_height=HEIGHT,
        save_folder=f"{save_folder}/../",
    )

    # 共享运行状态
    is_running = [True]  # 用list封装成可变对象，供线程共享状态

    # 启动UDP服务器线程
    udp_thread = threading.Thread(
        target=udp_server, args=(data, actuator_names, is_running), daemon=True
    )
    udp_thread.start()

    # 启动相机捕获线程

    camera_thread = None
    if camera_id is not None:
        camera_thread = threading.Thread(
            target=camera_capture_thread,
            args=(model, data, camera_name, save_folder, is_running),
            daemon=True,
        )
        camera_thread.start()

    # 启动相机位置发送线程
    camera_pose_thread = None
    if camera_id is not None:
        camera_pose_thread = threading.Thread(
            target=camera_pose_sender_thread,
            args=(model, data, camera_name, is_running),
            daemon=True,
        )
        camera_pose_thread.start()

    # Launch the viewer
    with mujoco.viewer.launch_passive(model, data) as viewer:
        # Set camera
        viewer.cam.distance = 3.0
        viewer.cam.lookat[0] = 0.0
        viewer.cam.lookat[1] = 0.0
        viewer.cam.lookat[2] = 0.5
        viewer.cam.elevation = -20
        viewer.cam.azimuth = 180

        # Run the simulation
        while viewer.is_running():
            step_start = data.time

            # Step the simulation
            with data_lock:
                mujoco.mj_step(model, data)

            # Update the viewer
            viewer.sync()

            # Control the simulation speed
            time_until_next_step = (
                model.opt.timestep - (data.time - step_start)
            ) / SIMULATION_SPEED_FACTOR
            if time_until_next_step > 0:
                time.sleep(time_until_next_step)

    # 当退出viewer时
    is_running[0] = False

    # 等待线程结束
    udp_thread.join()
    if camera_thread:
        camera_thread.join()
    if camera_pose_thread:
        camera_pose_thread.join()

    print("Program ended")


if __name__ == "__main__":
    main()
