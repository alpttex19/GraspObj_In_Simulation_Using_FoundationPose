#!/usr/bin/env python3
"""
检测模块适配器 - 将 run_demo.py 的检测功能封装为UDP服务
"""

import socket
import threading
import json
import time
import logging
import numpy as np
import os
import trimesh
import cv2
from pathlib import Path

# 导入您的检测相关模块
try:
    from estimater import *
    from datareader import *
except ImportError as e:
    logging.error(f"无法导入检测模块: {e}")


class DetectionAdapter:
    """检测适配器 - 封装检测功能并提供UDP接口"""
    
    def __init__(self, mesh_file: str = None, debug_level: int = 1):
        """
        初始化检测适配器
        
        Args:
            mesh_file: 目标物体的mesh文件路径
            debug_level: 调试级别
        """
        self.setup_logging()
        
        # 通信配置
        self.cmd_port = 12347      # 接收检测命令
        self.result_port = 12348   # 发送检测结果
        
        # 检测配置
        self.mesh_file = mesh_file or self.get_default_mesh_file()
        self.debug_level = debug_level
        self.scene_dir = "./drone_picture"  # 场景数据目录
        
        # 检测组件
        self.estimator = None
        self.mesh = None
        self.reader = None
        
        # 控制标志
        self.is_running = True
        self.detection_active = False
        
        # 套接字
        self.cmd_socket = None
        self.result_socket = None
        
        # 检测结果
        self.last_detection_result = None
        
        self.logger.info("检测适配器初始化完成")
    
    def setup_logging(self):
        """设置日志"""
        logging.basicConfig(
            level=logging.INFO,
            format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
        )
        self.logger = logging.getLogger('DetectionAdapter')
    
    def get_default_mesh_file(self) -> str:
        """获取默认mesh文件路径"""
        code_dir = os.path.dirname(os.path.realpath(__file__))
        return f"{code_dir}/demo_data/drone_picture_2/mesh/planex3.obj"
    
    def setup_communication(self):
        """设置UDP通信"""
        try:
            # 接收命令的套接字
            self.cmd_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.cmd_socket.bind(('0.0.0.0', self.cmd_port))
            self.cmd_socket.settimeout(1.0)
            
            # 发送结果的套接字
            self.result_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            
            self.logger.info(f"UDP通信设置完成 - 命令端口: {self.cmd_port}, 结果端口: {self.result_port}")
        except Exception as e:
            self.logger.error(f"UDP通信设置失败: {e}")
            raise
    
    def initialize_detector(self):
        """初始化检测器"""
        try:
            self.logger.info("正在初始化检测器...")
            
            # 检查mesh文件是否存在
            if not os.path.exists(self.mesh_file):
                self.logger.error(f"Mesh文件不存在: {self.mesh_file}")
                return False
            
            # 加载mesh
            self.mesh = trimesh.load(self.mesh_file, force="mesh")
            self.logger.info(f"加载mesh文件: {self.mesh_file}")
            
            # 计算边界框
            to_origin, extents = trimesh.bounds.oriented_bounds(self.mesh)
            bbox = np.stack([-extents / 2, extents / 2], axis=0).reshape(2, 3)
            
            # 初始化检测组件
            scorer = ScorePredictor()
            refiner = PoseRefinePredictor()
            glctx = dr.RasterizeCudaContext()
            
            self.estimator = FoundationPose(
                model_pts=self.mesh.vertices,
                model_normals=self.mesh.vertex_normals,
                mesh=self.mesh,
                scorer=scorer,
                refiner=refiner,
                debug_dir="./debug",
                debug=self.debug_level,
                glctx=glctx,
            )
            
            self.logger.info("检测器初始化完成")
            return True
            
        except Exception as e:
            self.logger.error(f"检测器初始化失败: {e}")
            return False
    
    def wait_for_new_images(self, timeout: float = 30.0) -> bool:
        """等待新的图像数据"""
        start_time = time.time()
        rgb_dir = Path(self.scene_dir) / "rgb"
        depth_dir = Path(self.scene_dir) / "depth"
        
        # 记录初始文件数量
        initial_rgb_count = len(list(rgb_dir.glob("*.png"))) if rgb_dir.exists() else 0
        initial_depth_count = len(list(depth_dir.glob("*.png"))) if depth_dir.exists() else 0
        
        self.logger.info(f"等待新图像... 当前RGB: {initial_rgb_count}, 深度: {initial_depth_count}")
        
        while time.time() - start_time < timeout:
            if rgb_dir.exists() and depth_dir.exists():
                current_rgb_count = len(list(rgb_dir.glob("*.png")))
                current_depth_count = len(list(depth_dir.glob("*.png")))
                
                if current_rgb_count > initial_rgb_count and current_depth_count > initial_depth_count:
                    self.logger.info("检测到新图像")
                    return True
            
            time.sleep(0.5)
        
        self.logger.warning("等待新图像超时")
        return False
    
    def setup_reader(self) -> bool:
        """设置数据读取器"""
        try:
            if not os.path.exists(self.scene_dir):
                self.logger.error(f"场景目录不存在: {self.scene_dir}")
                return False
            
            self.reader = YcbineoatReader(
                video_dir=self.scene_dir,
                shorter_side=None,
                zfar=np.inf
            )
            
            if len(self.reader.color_files) == 0:
                self.logger.warning("未找到图像文件")
                return False
            
            self.logger.info(f"数据读取器设置完成，找到 {len(self.reader.color_files)} 个图像文件")
            return True
            
        except Exception as e:
            self.logger.error(f"设置数据读取器失败: {e}")
            return False
    
    def perform_detection(self) -> Dict[str, Any]:
        """执行目标检测"""
        result = {
            'success': False,
            'pose': None,
            'confidence': 0.0,
            'timestamp': time.time(),
            'error_message': ''
        }
        
        try:
            self.logger.info("开始执行目标检测...")
            
            # 等待新图像
            if not self.wait_for_new_images():
                result['error_message'] = "等待新图像超时"
                return result
            
            # 重新设置读取器以获取最新图像
            if not self.setup_reader():
                result['error_message'] = "设置数据读取器失败"
                return result
            
            # 使用最新的图像进行检测
            latest_index = len(self.reader.color_files) - 1
            
            color = self.reader.get_color(latest_index)
            depth = self.reader.get_depth(latest_index)
            
            if color is None or depth is None:
                result['error_message'] = "无法读取图像数据"
                return result
            
            self.logger.info(f"使用图像索引 {latest_index} 进行检测")
            
            # 如果是第一次检测，需要注册
            if not hasattr(self, '_is_registered') or not self._is_registered:
                # 尝试使用简单的mask（整个图像区域）
                mask = np.ones((color.shape[0], color.shape[1]), dtype=bool)
                
                # 或者尝试基于深度生成mask
                valid_depth = (depth > 0.001) & (depth < 2.0)
                if np.sum(valid_depth) > 1000:  # 确保有足够的有效深度点
                    mask = valid_depth
                
                pose = self.estimator.register(
                    K=self.reader.K,
                    rgb=color,
                    depth=depth,
                    ob_mask=mask,
                    iteration=5
                )
                
                self._is_registered = True
                self.logger.info("完成目标注册")
            else:
                # 跟踪模式
                pose = self.estimator.track_one(
                    rgb=color,
                    depth=depth,
                    K=self.reader.K,
                    iteration=2
                )
                self.logger.info("完成目标跟踪")
            
            if pose is not None:
                # 提取位置和旋转
                position = pose[:3, 3]
                rotation = pose[:3, :3]
                
                # 计算置信度（简化版本，可以根据实际情况改进）
                confidence = self.calculate_confidence(pose, color, depth)
                
                result.update({
                    'success': True,
                    'pose': {
                        'position': position.tolist(),
                        'rotation': rotation.tolist(),
                        'transformation_matrix': pose.tolist()
                    },
                    'confidence': confidence
                })
                
                self.logger.info(f"检测成功 - 位置: {position}, 置信度: {confidence:.3f}")
                
                # 保存检测结果用于调试
                if self.debug_level >= 2:
                    self.save_debug_info(pose, color, latest_index)
            else:
                result['error_message'] = "检测算法返回空结果"
                self.logger.warning("检测失败: 算法返回空结果")
        
        except Exception as e:
            result['error_message'] = str(e)
            self.logger.error(f"检测过程中发生异常: {e}")
        
        return result
    
    def calculate_confidence(self, pose: np.ndarray, color: np.ndarray, depth: np.ndarray) -> float:
        """计算检测置信度"""
        try:
            # 简化的置信度计算
            # 可以基于重投影误差、深度一致性等因素
            
            # 基础置信度
            confidence = 0.8
            
            # 检查位置是否合理（不能太近或太远）
            position = pose[:3, 3]
            distance = np.linalg.norm(position)
            
            if 0.2 < distance < 2.0:  # 合理距离范围
                confidence += 0.1
            else:
                confidence -= 0.2
            
            # 检查旋转矩阵是否有效
            rotation = pose[:3, :3]
            if np.allclose(np.dot(rotation, rotation.T), np.eye(3), atol=1e-2):
                confidence += 0.05
            else:
                confidence -= 0.1
            
            # 限制置信度范围
            confidence = max(0.0, min(1.0, confidence))
            
            return confidence
            
        except Exception as e:
            self.logger.error(f"计算置信度失败: {e}")
            return 0.5  # 默认中等置信度
    
    def save_debug_info(self, pose: np.ndarray, color: np.ndarray, image_index: int):
        """保存调试信息"""
        try:
            debug_dir = Path("./debug/detection")
            debug_dir.mkdir(parents=True, exist_ok=True)
            
            # 保存位姿信息
            pose_file = debug_dir / f"pose_{image_index:04d}.txt"
            np.savetxt(pose_file, pose)
            
            # 保存图像（如果需要）
            if self.debug_level >= 3:
                image_file = debug_dir / f"image_{image_index:04d}.jpg"
                cv2.imwrite(str(image_file), cv2.cvtColor(color, cv2.COLOR_RGB2BGR))
            
            self.logger.debug(f"调试信息已保存到 {debug_dir}")
            
        except Exception as e:
            self.logger.error(f"保存调试信息失败: {e}")
    
    def send_detection_result(self, result: Dict[str, Any]):
        """发送检测结果"""
        try:
            message = json.dumps(result)
            self.result_socket.sendto(
                message.encode('utf-8'),
                ('127.0.0.1', self.result_port)
            )
            self.logger.info(f"检测结果已发送: 成功={result['success']}")
        except Exception as e:
            self.logger.error(f"发送检测结果失败: {e}")
    
    def handle_detection_command(self, command: Dict[str, Any]):
        """处理检测命令"""
        try:
            action = command.get('action', '')
            
            if action == 'start_detection':
                self.logger.info("接收到检测命令")
                
                if not self.detection_active:
                    self.detection_active = True
                    
                    # 在新线程中执行检测
                    detection_thread = threading.Thread(
                        target=self.run_detection_process,
                        daemon=True
                    )
                    detection_thread.start()
                else:
                    self.logger.warning("检测已在进行中")
            
            elif action == 'stop_detection':
                self.detection_active = False
                self.logger.info("停止检测")
            
            elif action == 'reset':
                self._is_registered = False
                self.logger.info("重置检测器状态")
            
            else:
                self.logger.warning(f"未知命令: {action}")
                
        except Exception as e:
            self.logger.error(f"处理检测命令失败: {e}")
    
    def run_detection_process(self):
        """运行检测过程"""
        try:
            result = self.perform_detection()
            self.last_detection_result = result
            self.send_detection_result(result)
        except Exception as e:
            error_result = {
                'success': False,
                'pose': None,
                'confidence': 0.0,
                'timestamp': time.time(),
                'error_message': str(e)
            }
            self.send_detection_result(error_result)
        finally:
            self.detection_active = False
    
    def listen_for_commands(self):
        """监听检测命令"""
        self.logger.info("开始监听检测命令...")
        
        while self.is_running:
            try:
                data, addr = self.cmd_socket.recvfrom(1024)
                command = json.loads(data.decode('utf-8'))
                
                self.logger.debug(f"接收到命令: {command}")
                self.handle_detection_command(command)
                
            except socket.timeout:
                continue
            except json.JSONDecodeError as e:
                self.logger.error(f"JSON解析失败: {e}")
            except Exception as e:
                self.logger.error(f"处理命令时发生异常: {e}")
    
    def start(self):
        """启动检测适配器"""
        try:
            self.logger.info("启动检测适配器...")
            
            # 设置通信
            self.setup_communication()
            
            # 初始化检测器
            if not self.initialize_detector():
                raise Exception("检测器初始化失败")
            
            # 开始监听命令
            self.listen_for_commands()
            
        except KeyboardInterrupt:
            self.logger.info("接收到中断信号")
        except Exception as e:
            self.logger.error(f"启动失败: {e}")
        finally:
            self.shutdown()
    
    def shutdown(self):
        """关闭检测适配器"""
        self.logger.info("正在关闭检测适配器...")
        
        self.is_running = False
        self.detection_active = False
        
        # 关闭套接字
        if self.cmd_socket:
            self.cmd_socket.close()
        if self.result_socket:
            self.result_socket.close()
        
        self.logger.info("检测适配器已关闭")


def main():
    """主函数"""
    import argparse
    
    parser = argparse.ArgumentParser(description="检测模块适配器")
    parser.add_argument(
        "--mesh_file",
        type=str,
        help="目标物体mesh文件路径"
    )
    parser.add_argument(
        "--debug_level",
        type=int,
        default=1,
        help="调试级别 (0-3)"
    )
    
    args = parser.parse_args()
    
    # 创建检测适配器
    adapter = DetectionAdapter(
        mesh_file=args.mesh_file,
        debug_level=args.debug_level
    )
    
    try:
        adapter.start()
    except KeyboardInterrupt:
        print("\n接收到中断信号，正在关闭...")
    finally:
        adapter.shutdown()


if __name__ == "__main__":
    main()