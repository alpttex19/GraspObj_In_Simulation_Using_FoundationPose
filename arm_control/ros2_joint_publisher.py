#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
import time
import yaml
import os


class JointControlPublisher(Node):
    def __init__(self):
        super().__init__("joint_control_publisher")

        # Create publisher for joint commands
        self.joint_publisher = self.create_publisher(JointState, "/joint_commands", 10)

        # Load configuration
        self.load_config()

        self.get_logger().info("Joint Control Publisher initialized")

    def load_config(self):
        """加载配置文件"""
        try:
            # 获取包路径
            config_path = os.path.join(
                os.path.dirname(os.path.abspath(__file__)),
                "config",
                "simulation_params.yaml",
            )

            # 如果包路径不存在，尝试当前目录
            if not os.path.exists(config_path):
                config_path = "config/simulation_params.yaml"

            # 如果还是不存在，尝试直接使用文件名
            if not os.path.exists(config_path):
                config_path = "simulation_params.yaml"

            with open(config_path, "r", encoding="utf-8") as file:
                self.config = yaml.safe_load(file)

            self.get_logger().info(f"Configuration loaded from: {config_path}")

        except Exception as e:
            self.get_logger().error(f"Failed to load configuration: {e}")
            self.config = {}

    def get_sequence_config(self, sequence_name):
        """获取指定序列的配置"""
        try:
            return self.config["grasp_sequences"][sequence_name]
        except KeyError:
            self.get_logger().error(
                f"Sequence {sequence_name} not found in configuration"
            )
            return None

    def publish_joint_state(self, joint_dict):
        """发布关节状态"""
        msg = JointState()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()

        # 将字典转换为JointState消息
        msg.name = list(joint_dict.keys())
        msg.position = list(joint_dict.values())

        self.joint_publisher.publish(msg)
        self.get_logger().debug(f"Published joint state: {joint_dict}")

    def execute_sequence(self, sequence_config):
        """执行单个序列"""
        if sequence_config is None:
            return

        sequence_name = sequence_config.get("name", "unknown")
        description = sequence_config.get("description", "")
        num_steps = sequence_config.get("num_steps", 20)
        step_delay = sequence_config.get("step_delay", 0.1)
        initial_positions = sequence_config.get("initial_positions", {})
        target_positions = sequence_config.get("target_positions", {})

        self.get_logger().info(f"Executing sequence: {sequence_name} - {description}")

        # 计算步长
        step_sizes = {
            key: (target_positions.get(key, 0) - initial_positions.get(key, 0))
            / num_steps
            for key in set(
                list(initial_positions.keys()) + list(target_positions.keys())
            )
        }

        current_values = initial_positions.copy()

        # 发布初始位置
        if current_values:
            self.publish_joint_state(current_values)
            time.sleep(1.0)

        # 插值发布
        for step in range(num_steps):
            for key in current_values:
                if key in step_sizes:
                    current_values[key] += step_sizes[key]

            # 添加目标位置中的新关节
            for key in target_positions:
                if key not in current_values:
                    current_values[key] = target_positions[key] * (step + 1) / num_steps

            self.publish_joint_state(current_values)
            time.sleep(step_delay)

        self.get_logger().info(f"Completed sequence: {sequence_name}")

    def run_complete_sequence(self):
        """运行完整的抓取序列"""
        try:
            complete_config = self.config.get("complete_grasp_sequence", {})
            sequence_names = complete_config.get("sequences", [])
            pause_between = complete_config.get("pause_between_sequences", 1.0)

            self.get_logger().info("Starting complete grasp sequence...")
            self.get_logger().info(f"Total sequences to execute: {len(sequence_names)}")

            for i, sequence_name in enumerate(sequence_names):
                self.get_logger().info(f"Progress: {i+1}/{len(sequence_names)}")

                sequence_config = self.get_sequence_config(sequence_name)
                if sequence_config:
                    self.execute_sequence(sequence_config)

                    # 序列间暂停
                    if i < len(sequence_names) - 1:  # 不是最后一个序列
                        time.sleep(pause_between)
                else:
                    self.get_logger().warning(
                        f"Skipping undefined sequence: {sequence_name}"
                    )

            self.get_logger().info("Complete grasp sequence finished!")

        except Exception as e:
            self.get_logger().error(f"Error running complete sequence: {e}")

    def run_single_sequence(self, sequence_name):
        """运行单个序列"""
        sequence_config = self.get_sequence_config(sequence_name)
        if sequence_config:
            self.execute_sequence(sequence_config)
        else:
            self.get_logger().error(f"Sequence {sequence_name} not found")

    def list_available_sequences(self):
        """列出所有可用序列"""
        try:
            sequences = self.config.get("grasp_sequences", {})
            self.get_logger().info("Available sequences:")
            for seq_name, seq_config in sequences.items():
                description = seq_config.get("description", "No description")
                self.get_logger().info(f"  - {seq_name}: {description}")
        except Exception as e:
            self.get_logger().error(f"Error listing sequences: {e}")


def main(args=None):
    rclpy.init(args=args)

    joint_publisher = JointControlPublisher()

    try:
        # 列出可用序列
        joint_publisher.list_available_sequences()

        # 运行完整序列
        joint_publisher.run_complete_sequence()

        # 保持节点运行
        rclpy.spin(joint_publisher)

    except KeyboardInterrupt:
        joint_publisher.get_logger().info("Shutting down...")
    finally:
        joint_publisher.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
