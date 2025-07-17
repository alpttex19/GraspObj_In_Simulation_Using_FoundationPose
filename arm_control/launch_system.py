#!/usr/bin/env python3
"""
系统启动脚本 - 协调启动所有组件
"""

import subprocess
import time
import signal
import sys
import threading
import logging
from pathlib import Path
import argparse


class SystemLauncher:
    """系统启动器"""
    
    def __init__(self):
        self.processes = {}
        self.is_running = True
        self.setup_logging()
        
    def setup_logging(self):
        """设置日志"""
        logging.basicConfig(
            level=logging.INFO,
            format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
        )
        self.logger = logging.getLogger('SystemLauncher')
    
    def start_mujoco_simulation(self):
        """启动MuJoCo仿真"""
        try:
            self.logger.info("启动MuJoCo仿真...")
            process = subprocess.Popen(
                [sys.executable, "mujoco_main.py"],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True
            )
            self.processes['mujoco'] = process
            self.logger.info("MuJoCo仿真已启动")
            return True
        except Exception as e:
            self.logger.error(f"启动MuJoCo仿真失败: {e}")
            return False
    
    def start_blender_renderer(self):
        """启动Blender渲染器"""
        try:
            self.logger.info("启动Blender渲染器...")
            process = subprocess.Popen(
                [sys.executable, "blender_main.py"],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True
            )
            self.processes['blender'] = process
            self.logger.info("Blender渲染器已启动")
            return True
        except Exception as e:
            self.logger.error(f"启动Blender渲染器失败: {e}")
            return False
    
    def start_detection_adapter(self, mesh_file: str = None, debug_level: int = 1):
        """启动检测适配器"""
        try:
            self.logger.info("启动检测适配器...")
            cmd = [sys.executable, "detection_adapter.py"]
            
            if mesh_file:
                cmd.extend(["--mesh_file", mesh_file])
            cmd.extend(["--debug_level", str(debug_level)])
            
            process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True
            )
            self.processes['detection'] = process
            self.logger.info("检测适配器已启动")
            return True
        except Exception as e:
            self.logger.error(f"启动检测适配器失败: {e}")
            return False
    
    def start_main_controller(self):
        """启动主控制器"""
        try:
            self.logger.info("启动主控制器...")
            process = subprocess.Popen(
                [sys.executable, "main_controller.py"],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True
            )
            self.processes['controller'] = process
            self.logger.info("主控制器已启动")
            return True
        except Exception as e:
            self.logger.error(f"启动主控制器失败: {e}")
            return False
    
    def monitor_processes(self):
        """监控进程状态"""
        while self.is_running:
            for name, process in list(self.processes.items()):
                if process.poll() is not None:
                    self.logger.warning(f"进程 {name} 已退出")
                    
                    # 读取输出
                    stdout, stderr = process.communicate()
                    if stdout:
                        self.logger.info(f"{name} 输出: {stdout}")
                    if stderr:
                        self.logger.error(f"{name} 错误: {stderr}")
                    
                    # 从列表中移除
                    del self.processes[name]
            
            time.sleep(2.0)
    
    def launch_sequential(self, mesh_file: str = None, debug_level: int = 1):
        """顺序启动所有组件"""
        try:
            self.logger.info("开始启动系统组件...")
            
            # 1. 启动MuJoCo仿真
            if not self.start_mujoco_simulation():
                return False
            time.sleep(3.0)  # 等待MuJoCo初始化
            
            # 2. 启动Blender渲染器
            if not self.start_blender_renderer():
                return False
            time.sleep(5.0)  # 等待Blender初始化
            
            # 3. 启动检测适配器
            if not self.start_detection_adapter(mesh_file, debug_level):
                return False
            time.sleep(3.0)  # 等待检测器初始化
            
            # 4. 启动主控制器
            if not self.start_main_controller():
                return False
            
            self.logger.info("所有组件启动完成!")
            return True
            
        except Exception as e:
            self.logger.error(f"启动过程中发生异常: {e}")
            return False
    
    def shutdown_all(self):
        """关闭所有进程"""
        self.logger.info("正在关闭所有进程...")
        self.is_running = False
        
        for name, process in self.processes.items():
            try:
                self.logger.info(f"终止进程: {name}")
                process.terminate()
                
                # 等待进程退出
                try:
                    process.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    self.logger.warning(f"强制杀死进程: {name}")
                    process.kill()
                    
            except Exception as e:
                self.logger.error(f"关闭进程 {name} 失败: {e}")
        
        self.processes.clear()
        self.logger.info("所有进程已关闭")
    
    def signal_handler(self, signum, frame):
        """信号处理器"""
        self.logger.info(f"接收到信号 {signum}")
        self.shutdown_all()
        sys.exit(0)


def create_simple_test_client():
    """创建简单的测试客户端"""
    test_client_code = '''#!/usr/bin/env python3
"""
简单测试客户端 - 用于触发检测和监控系统状态
"""

import socket
import json
import time

def send_detection_command():
    """发送检测命令"""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        command = {
            'action': 'start_detection',
            'timestamp': time.time()
        }
        message = json.dumps(command)
        sock.sendto(message.encode('utf-8'), ('127.0.0.1', 12347))
        sock.close()
        print("检测命令已发送")
    except Exception as e:
        print(f"发送检测命令失败: {e}")

def monitor_system_status():
    """监控系统状态"""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('0.0.0.0', 12349))
        sock.settimeout(5.0)
        
        print("监控系统状态...")
        while True:
            try:
                data, addr = sock.recvfrom(1024)
                status = json.loads(data.decode('utf-8'))
                print(f"系统状态: {status['current_state']}")
            except socket.timeout:
                continue
            except KeyboardInterrupt:
                break
                
    except Exception as e:
        print(f"监控状态失败: {e}")
    finally:
        sock.close()

if __name__ == "__main__":
    import sys
    if len(sys.argv) > 1:
        if sys.argv[1] == "detect":
            send_detection_command()
        elif sys.argv[1] == "monitor":
            monitor_system_status()
        else:
            print("用法: python test_client.py [detect|monitor]")
    else:
        print("用法: python test_client.py [detect|monitor]")
'''
    
    with open("test_client.py", "w", encoding="utf-8") as f:
        f.write(test_client_code)
    
    print("测试客户端已创建: test_client.py")


def main():
    """主函数"""
    parser = argparse.ArgumentParser(description="系统启动器")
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
    parser.add_argument(
        "--create_test_client",
        action="store_true",
        help="创建测试客户端"
    )
    parser.add_argument(
        "--component",
        type=str,
        choices=["all", "mujoco", "blender", "detection", "controller"],
        default="all",
        help="启动指定组件"
    )
    
    args = parser.parse_args()
    
    # 创建测试客户端
    if args.create_test_client:
        create_simple_test_client()
        return
    
    # 创建启动器
    launcher = SystemLauncher()
    
    # 设置信号处理
    signal.signal(signal.SIGINT, launcher.signal_handler)
    signal.signal(signal.SIGTERM, launcher.signal_handler)
    
    try:
        if args.component == "all":
            # 启动所有组件
            if launcher.launch_sequential(args.mesh_file, args.debug_level):
                # 启动监控线程
                monitor_thread = threading.Thread(
                    target=launcher.monitor_processes,
                    daemon=True
                )
                monitor_thread.start()
                
                print("=" * 60)
                print("系统已启动完成!")
                print("=" * 60)
                print("组件状态:")
                for name in launcher.processes:
                    print(f"  - {name}: 运行中")
                print()
                print("可用命令:")
                print("  python test_client.py detect   - 触发目标检测")
                print("  python test_client.py monitor  - 监控系统状态")
                print("  Ctrl+C                        - 关闭系统")
                print("=" * 60)
                
                # 保持主线程运行
                while launcher.is_running:
                    time.sleep(1.0)
            else:
                print("系统启动失败")
                launcher.shutdown_all()
        
        elif args.component == "mujoco":
            launcher.start_mujoco_simulation()
        elif args.component == "blender":
            launcher.start_blender_renderer()
        elif args.component == "detection":
            launcher.start_detection_adapter(args.mesh_file, args.debug_level)
        elif args.component == "controller":
            launcher.start_main_controller()
        
        # 等待进程结束
        if launcher.processes:
            for process in launcher.processes.values():
                process.wait()
    
    except KeyboardInterrupt:
        print("\n接收到中断信号")
    except Exception as e:
        print(f"系统运行异常: {e}")
    finally:
        launcher.shutdown_all()


if __name__ == "__main__":
    main()