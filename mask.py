import cv2
import numpy as np
import matplotlib.pyplot as plt
from pathlib import Path


def create_black_mask(image_path, output_path=None, threshold=30, show_result=True):
    """
    创建掩膜：黑色区域变为白色，其余区域变为黑色

    Args:
        image_path (str): 输入图片路径
        output_path (str, optional): 输出掩膜路径
        threshold (int): 黑色检测阈值 (0-255)，值越小检测越严格
        show_result (bool): 是否显示结果

    Returns:
        numpy.ndarray: 生成的掩膜图像
    """

    # 读取图像
    image = cv2.imread(image_path)
    if image is None:
        raise ValueError(f"无法读取图像: {image_path}")

    # 转换为灰度图
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    # 创建掩膜：灰度值小于阈值的像素被认为是黑色
    # 黑色区域在掩膜中为白色(255)，其余区域为黑色(0)
    mask = np.where(gray < threshold, 255, 0).astype(np.uint8)

    # 保存掩膜
    if output_path is None:
        input_path = Path(image_path)
        output_path = input_path.parent / f"{input_path.stem}_mask{input_path.suffix}"

    cv2.imwrite(str(output_path), mask)
    print(f"掩膜已保存至: {output_path}")

    # 显示结果
    if show_result:
        plt.figure(figsize=(15, 5))

        # 原图
        plt.subplot(1, 3, 1)
        plt.imshow(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        plt.title("原图")
        plt.axis("off")

        # 灰度图
        plt.subplot(1, 3, 2)
        plt.imshow(gray, cmap="gray")
        plt.title("灰度图")
        plt.axis("off")

        # 掩膜
        plt.subplot(1, 3, 3)
        plt.imshow(mask, cmap="gray")
        plt.title(f"掩膜 (阈值={threshold})")
        plt.axis("off")

        plt.tight_layout()
        plt.show()

    return mask


def create_black_mask_advanced(
    image_path, output_path=None, method="threshold", show_result=True
):
    """
    高级掩膜生成，支持多种检测方法

    Args:
        image_path (str): 输入图片路径
        output_path (str, optional): 输出掩膜路径
        method (str): 检测方法 ('threshold', 'otsu', 'adaptive', 'hsv')
        show_result (bool): 是否显示结果

    Returns:
        numpy.ndarray: 生成的掩膜图像
    """

    # 读取图像
    image = cv2.imread(image_path)
    if image is None:
        raise ValueError(f"无法读取图像: {image_path}")

    # 转换为灰度图
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    if method == "threshold":
        # 简单阈值法
        _, mask = cv2.threshold(gray, 30, 255, cv2.THRESH_BINARY)

    elif method == "otsu":
        # Otsu自动阈值
        _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

    elif method == "adaptive":
        # 自适应阈值
        mask = cv2.adaptiveThreshold(
            gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY, 11, 2
        )

    elif method == "hsv":
        # 基于HSV颜色空间的黑色检测
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        # 定义黑色范围
        lower_black = np.array([0, 0, 0])
        upper_black = np.array([180, 255, 30])  # 调整V通道上限来控制黑色检测

        # 创建掩膜
        mask = cv2.inRange(hsv, lower_black, upper_black)

    else:
        raise ValueError(f"不支持的方法: {method}")

    # 形态学操作去除噪声
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)  # 闭运算
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)  # 开运算

    # 保存掩膜
    if output_path is None:
        input_path = Path(image_path)
        output_path = (
            input_path.parent / f"{input_path.stem}_mask_{method}{input_path.suffix}"
        )

    cv2.imwrite(str(output_path), mask)
    print(f"掩膜已保存至: {output_path}")

    # 显示结果
    if show_result:
        plt.figure(figsize=(20, 5))

        # 原图
        plt.subplot(1, 4, 1)
        plt.imshow(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        plt.title("原图")
        plt.axis("off")

        # 灰度图
        plt.subplot(1, 4, 2)
        plt.imshow(gray, cmap="gray")
        plt.title("灰度图")
        plt.axis("off")

        # 掩膜
        plt.subplot(1, 4, 3)
        plt.imshow(mask, cmap="gray")
        plt.title(f"掩膜 ({method})")
        plt.axis("off")

        # 应用掩膜的结果
        masked_image = cv2.bitwise_and(image, image, mask=mask)
        plt.subplot(1, 4, 4)
        plt.imshow(cv2.cvtColor(masked_image, cv2.COLOR_BGR2RGB))
        plt.title("应用掩膜后")
        plt.axis("off")

        plt.tight_layout()
        plt.show()

    return mask


def batch_create_masks(input_folder, output_folder=None, threshold=30):
    """
    批量处理文件夹中的所有图片

    Args:
        input_folder (str): 输入文件夹路径
        output_folder (str, optional): 输出文件夹路径
        threshold (int): 黑色检测阈值
    """

    input_path = Path(input_folder)
    if output_folder is None:
        output_path = input_path / "masks"
    else:
        output_path = Path(output_folder)

    output_path.mkdir(parents=True, exist_ok=True)

    # 支持的图像格式
    image_extensions = [".jpg", ".jpeg", ".png", ".bmp", ".tiff", ".tif"]

    # 处理所有图像文件
    processed_count = 0
    for image_file in input_path.iterdir():
        if image_file.suffix.lower() in image_extensions:
            try:
                output_file = output_path / f"{image_file.stem}_mask{image_file.suffix}"
                create_black_mask(
                    str(image_file), str(output_file), threshold, show_result=False
                )
                processed_count += 1
                print(f"已处理: {image_file.name}")
            except Exception as e:
                print(f"处理 {image_file.name} 时出错: {e}")

    print(f"批量处理完成，共处理 {processed_count} 张图片")


def interactive_threshold_adjustment(image_path):
    """
    交互式调整阈值

    Args:
        image_path (str): 图像路径
    """

    image = cv2.imread(image_path)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    def update_mask(threshold):
        mask = np.where(gray < threshold, 255, 0).astype(np.uint8)

        plt.clf()
        plt.subplot(1, 3, 1)
        plt.imshow(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
        plt.title("原图")
        plt.axis("off")

        plt.subplot(1, 3, 2)
        plt.imshow(gray, cmap="gray")
        plt.title("灰度图")
        plt.axis("off")

        plt.subplot(1, 3, 3)
        plt.imshow(mask, cmap="gray")
        plt.title(f"掩膜 (阈值={threshold})")
        plt.axis("off")

        plt.tight_layout()
        plt.draw()

    # 创建交互式界面
    from matplotlib.widgets import Slider

    fig, ax = plt.subplots(figsize=(15, 5))
    plt.subplots_adjust(bottom=0.25)

    # 初始阈值
    initial_threshold = 30
    update_mask(initial_threshold)

    # 创建滑块
    ax_threshold = plt.axes([0.1, 0.1, 0.8, 0.03])
    slider = Slider(
        ax_threshold, "阈值", 0, 100, valinit=initial_threshold, valfmt="%d"
    )

    def on_threshold_change(val):
        update_mask(int(val))

    slider.on_changed(on_threshold_change)

    plt.show()


# 使用示例
if __name__ == "__main__":
    # 基础用法
    # mask = create_black_mask("round.png", threshold=30)

    # 高级用法 - 不同方法对比
    methods = ["threshold", "otsu", "adaptive", "hsv"]
    for method in methods:
        mask = create_black_mask_advanced("round.png", method=method)

    # 批量处理
    # batch_create_masks("input_folder", "output_folder")

    # 交互式调整阈值
    # interactive_threshold_adjustment("round.png")

    print("请取消注释相应的代码行来使用不同功能")
    print("\n可用函数:")
    print("1. create_black_mask() - 基础掩膜生成")
    print("2. create_black_mask_advanced() - 高级掩膜生成")
    print("3. batch_create_masks() - 批量处理")
    print("4. interactive_threshold_adjustment() - 交互式调整")
