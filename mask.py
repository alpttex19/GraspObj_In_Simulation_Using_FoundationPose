import cv2
import numpy as np
from matplotlib import pyplot as plt


def detect_light_blue_box(image_path, output_path=None, show_results=True):
    """
    检测图像中的淡蓝色方框并创建掩码

    Args:
        image_path: 输入图像路径
        output_path: 输出图像路径（可选）
        show_results: 是否显示结果
    """

    # 读取图像
    image = cv2.imread(image_path)
    if image is None:
        print(f"无法读取图像: {image_path}")
        return None

    # 转换为RGB格式（用于显示）
    image_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    original_image = image_rgb.copy()

    # 转换为HSV颜色空间，便于颜色检测
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    # 定义淡蓝色的HSV范围
    # 淡蓝色通常在HSV中的H值约为100-130
    lower_blue = np.array([90, 50, 50])  # 下限
    upper_blue = np.array([130, 255, 255])  # 上限

    # 创建淡蓝色掩码
    mask = cv2.inRange(hsv, lower_blue, upper_blue)

    # 形态学操作，去除噪点和填充空洞
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    # 寻找轮廓
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # 创建最终掩码
    final_mask = np.zeros(mask.shape, dtype=np.uint8)

    # 筛选方框形状的轮廓
    for contour in contours:
        # 计算轮廓面积
        area = cv2.contourArea(contour)

        # 过滤掉太小的区域
        if area < 100:
            continue

        # 计算轮廓的近似多边形
        epsilon = 0.02 * cv2.arcLength(contour, True)
        approx = cv2.approxPolyDP(contour, epsilon, True)

        # 检查是否为矩形（4个顶点）
        if len(approx) >= 4:
            # 计算边界矩形
            x, y, w, h = cv2.boundingRect(contour)

            # 检查长宽比，确保是方框而不是细长条
            aspect_ratio = w / h
            if 0.5 < aspect_ratio < 2.0:  # 相对方形的区域
                # 将该区域添加到最终掩码中
                cv2.fillPoly(final_mask, [contour], 255)

    # 创建结果图像
    result_image = image_rgb.copy()

    # 将掩码区域转换为灰度
    # 先将原图转换为灰度
    gray_image = cv2.cvtColor(image_rgb, cv2.COLOR_RGB2GRAY)

    # 在掩码区域应用灰度
    mask_3d = np.stack([final_mask] * 3, axis=-1) > 0
    result_image[mask_3d] = np.stack([gray_image] * 3, axis=-1)[mask_3d]

    # 保存结果
    if output_path:
        result_bgr = cv2.cvtColor(final_mask, cv2.COLOR_RGB2BGR)
        cv2.imwrite(output_path, result_bgr)
        print(f"结果已保存到: {output_path}")

    return result_image, final_mask


def detect_light_blue_box_advanced(image_path, output_path=None):
    """
    高级版本：使用更精确的颜色检测和形状分析
    """

    # 读取图像
    image = cv2.imread(image_path)
    if image is None:
        print(f"无法读取图像: {image_path}")
        return None

    image_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    original_image = image_rgb.copy()

    # 转换为LAB颜色空间，对光照变化更鲁棒
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)

    # 同时在HSV和LAB空间进行检测
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

    # HSV空间的淡蓝色检测
    lower_blue_hsv = np.array([90, 30, 30])
    upper_blue_hsv = np.array([130, 255, 255])
    mask_hsv = cv2.inRange(hsv, lower_blue_hsv, upper_blue_hsv)

    # RGB空间的淡蓝色检测
    lower_blue_rgb = np.array([100, 150, 180])  # 淡蓝色的RGB范围
    upper_blue_rgb = np.array([200, 255, 255])
    mask_rgb = cv2.inRange(image_rgb, lower_blue_rgb, upper_blue_rgb)

    # 合并两个掩码
    mask_combined = cv2.bitwise_or(mask_hsv, mask_rgb)

    # 更精细的形态学操作
    kernel_close = np.ones((5, 5), np.uint8)
    kernel_open = np.ones((3, 3), np.uint8)

    mask_combined = cv2.morphologyEx(mask_combined, cv2.MORPH_CLOSE, kernel_close)
    mask_combined = cv2.morphologyEx(mask_combined, cv2.MORPH_OPEN, kernel_open)

    # 寻找轮廓
    contours, _ = cv2.findContours(
        mask_combined, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )

    # 创建最终掩码
    final_mask = np.zeros(mask_combined.shape, dtype=np.uint8)

    # 分析轮廓
    for contour in contours:
        area = cv2.contourArea(contour)

        # 过滤小区域
        if area < 200:
            continue

        # 计算轮廓的凸包
        hull = cv2.convexHull(contour)
        hull_area = cv2.contourArea(hull)

        # 计算凸性比率
        if hull_area > 0:
            solidity = area / hull_area
            if solidity > 0.8:  # 形状相对规整
                # 计算边界矩形
                x, y, w, h = cv2.boundingRect(contour)
                aspect_ratio = w / h

                # 检查是否为方框形状
                if 0.3 < aspect_ratio < 3.0:
                    cv2.fillPoly(final_mask, [contour], 255)

    # 应用高斯模糊到掩码边缘，使过渡更自然
    final_mask_blur = cv2.GaussianBlur(final_mask, (5, 5), 0)

    # 保存结果
    if output_path:
        result_bgr = cv2.cvtColor(final_mask_blur, cv2.COLOR_RGB2BGR)
        cv2.imwrite(output_path, result_bgr)
        print(f"结果已保存到: {output_path}")

    return final_mask


# 使用示例
if __name__ == "__main__":
    # 基本用法
    image_path = "0000.png"  # 替换为您的图像路径
    output_path = "result.png"  # 输出路径

    # 方法1：基本检测
    print("使用基本检测方法...")
    result1, mask1 = detect_light_blue_box(image_path, output_path, show_results=True)

    # 方法2：高级检测
    print("使用高级检测方法...")
    mask2 = detect_light_blue_box_advanced(
        image_path, "result_advanced.png", show_results=True
    )

    # 如果需要手动调整颜色范围
    print("\n如果检测效果不理想，可以尝试调整颜色范围参数：")
    print("- 调整HSV范围：lower_blue_hsv 和 upper_blue_hsv")
    print("- 调整RGB范围：lower_blue_rgb 和 upper_blue_rgb")
    print("- 调整形态学操作的kernel大小")
    print("- 调整最小面积阈值")
