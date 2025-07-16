import cv2
import numpy as np
import matplotlib.pyplot as plt
import time


def visualize_depth_map(depth_path):
    # 读取深度图
    depth = cv2.imread(depth_path, cv2.IMREAD_UNCHANGED)  # 保持原始数据类型

    print(f"深度图形状: {depth.shape}")
    print(f"数据类型: {depth.dtype}")
    print(f"数值范围: {depth.min()} - {depth.max()}")

    # 方法1: 直接归一化到0-255
    if depth.max() > 255:
        print("深度图数值范围较大，进行归一化处理...")
        depth_normalized = (
            (depth - depth.min()) / (depth.max() - depth.min()) * 255
        ).astype(np.uint8)
    else:
        print("深度图数值范围适中，直接转换为uint8...")
        depth_normalized = depth.astype(np.uint8)

    # 方法2: 使用色彩映射
    depth_colored = cv2.applyColorMap(depth_normalized, cv2.COLORMAP_JET)

    # 显示结果
    plt.figure(figsize=(15, 5))

    plt.subplot(1, 3, 1)
    plt.imshow(depth, cmap="gray")
    plt.title("origingal depth map")
    plt.colorbar()

    plt.subplot(1, 3, 2)
    plt.imshow(depth_normalized, cmap="gray")
    plt.title("Normalized Depth Map")
    plt.colorbar()

    plt.subplot(1, 3, 3)
    plt.imshow(cv2.cvtColor(depth_colored, cv2.COLOR_BGR2RGB))
    plt.title("Colored Depth Map")

    plt.tight_layout()
    plt.savefig(
        f"./drone_picture/colored_depth/depth_visualization_{str(time.time())}.png"
    )


# 批量处理多个深度图
def process_depth_series(depth_folder):
    import os
    import glob

    depth_files = sorted(
        glob.glob(f"{depth_folder}/*.png"),
        key=lambda x: int(os.path.basename(x).split(".")[0]),
    )

    for depth_file in depth_files:
        print(f"处理: {depth_file}")
        visualize_depth_map(depth_file)


if __name__ == "__main__":
    # 示例路径，请替换为实际的深度图路径
    depth_image_path = "drone_picture/depth/0001.png"
    visualize_depth_map(depth_image_path)

    # 如果需要批量处理
    # depth_folder_path = "./depth"
    # process_depth_series(depth_folder_path)
