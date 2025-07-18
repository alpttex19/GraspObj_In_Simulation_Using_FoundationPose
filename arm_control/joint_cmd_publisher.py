#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简化的关节控制系统
"""

import time
import numpy as np
from typing import Dict, Any, List
from base import SubSystemBase, MessageType, SystemState, logger, SEQUENCE_CONFIG


class JointControllerSystem(SubSystemBase):
    """关节控制系统"""

    def __init__(self):
        super().__init__("joint_controller", 12349)

        # 关节参数
        self.joint_names = [f"joint{i+1}" for i in range(6)]
        self.initial_position = {name: 0.0 for name in self.joint_names}
        self.current_position = self.initial_position.copy()

        # 任务状态
        self.task_phases = [
            "approach_target",
            "grasp_object",
            "move_back_initial",
            "move_to_delivery",
            "open_hand",
            "place_object",
            "return_home",
        ]
        self.current_phase = 0
        self.phase_completed = False

        # 从原有的逆运动学求解器导入（简化版）
        try:
            from jaka_ik import IKCore
            from robot_manager import CasadiRobotManager

            self.ik_solver = IKCore()
            self.casadi_ik_solver = CasadiRobotManager()
        except ImportError:
            logger.warning("逆运动学求解器未找到，使用模拟结果")
            self.ik_solver = None
            self.casadi_ik_solver = None

        logger.info("关节控制系统已初始化")

    def solve_inverse_kinematics(self, target_pose):
        """求解逆运动学"""
        if self.casadi_ik_solver:
            while True:
                pos = np.array(target_pose)[:3, 3]
                rot = np.array(target_pose)[:3, :3]
                logger.error(f"pos:{pos}, rot:{rot}")
                q_solved, error = self.casadi_ik_solver.ik(pos=pos, rot=rot)

                if error < 1e-3:
                    return {
                        name: float(q_solved[i])
                        for i, name in enumerate(self.joint_names)
                    }
                else:
                    logger.warning(f"逆运动学求解失败，误差: {error}")

        # 返回默认位置
        return {name: 0.0 for name in self.joint_names}

    def interpolate_trajectory(
        self,
        start_pos: Dict[str, float],
        end_pos: Dict[str, float],
        num_steps: int = 20,
    ) -> List[Dict[str, float]]:
        """插值生成轨迹"""
        trajectory = []

        for step in range(num_steps + 1):
            alpha = step / num_steps
            current_pos = {}

            for joint in start_pos:
                start_val = start_pos.get(joint, 0.0)
                end_val = end_pos.get(joint, 0.0)
                current_pos[joint] = start_val + alpha * (end_val - start_val)

            trajectory.append(current_pos)

        return trajectory

    def execute_sequence(self, sequence_name: str) -> List[Dict[str, Any]]:
        """执行预定义的动作序列"""
        if sequence_name not in SEQUENCE_CONFIG:
            logger.error(f"序列 {sequence_name} 未找到")
            return []

        sequence = SEQUENCE_CONFIG[sequence_name]
        initial_pos = sequence.get("initial_positions", {})
        target_pos = sequence.get("target_positions", {})
        num_steps = sequence.get("num_steps", 20)

        # 转换numpy类型为Python类型
        initial_pos = {k: float(v) for k, v in initial_pos.items()}
        target_pos = {k: float(v) for k, v in target_pos.items()}

        trajectory = self.interpolate_trajectory(initial_pos, target_pos, num_steps)

        logger.info(f"执行序列: {sequence_name}")
        return trajectory

    def send_trajectory_to_mujoco(self, trajectory: List[Dict[str, float]]):
        """发送轨迹到MuJoCo"""
        for waypoint in trajectory:
            self.send_response(MessageType.EXECUTE_MOTION, waypoint, target_port=12345)
            time.sleep(0.1)  # 控制发送频率

    def execute_current_phase(self):
        """执行当前阶段"""
        if self.current_phase >= len(self.task_phases):
            logger.info("所有任务阶段完成")
            self.send_response(MessageType.MOTION_COMPLETED, {"success": True})
            return

        phase_name = self.task_phases[self.current_phase]
        logger.info(f"执行阶段 {self.current_phase + 1}: {phase_name}")

        try:
            if phase_name == "approach_target":
                # 移动到目标位置
                trajectory = self.interpolate_trajectory(
                    self.current_position, self.approach_target_joints
                )
                self.send_trajectory_to_mujoco(trajectory)
                self.current_position = self.approach_target_joints
                time.sleep(3)

            elif phase_name == "grasp_object":
                # 执行抓取序列
                trajectory = self.execute_sequence("finger_close_sequence")
                self.send_trajectory_to_mujoco(trajectory)
                time.sleep(2)

            elif phase_name == "move_back_initial":
                # 移动到放置位置
                trajectory = self.interpolate_trajectory(
                    self.current_position, self.initial_position
                )
                self.send_trajectory_to_mujoco(trajectory)
                self.current_position = self.initial_position

                time.sleep(2)

            elif phase_name == "move_to_delivery":
                # 移动到放置位置
                trajectory = self.interpolate_trajectory(
                    self.current_position, self.delivery_target_joints
                )
                self.send_trajectory_to_mujoco(trajectory)
                self.current_position = self.delivery_target_joints

                time.sleep(2)

            elif phase_name == "place_object":
                # 执行放置序列
                sequences = [
                    "gripper_close_sequence",
                    "slide_rod_extend_sequence",
                    "slide_rod_retract_sequence",
                    "gripper_open_sequence",
                ]
                for seq_name in sequences:
                    trajectory = self.execute_sequence(seq_name)
                    self.send_trajectory_to_mujoco(trajectory)

            elif phase_name == "open_hand":
                # 执行抓取序列
                trajectory = self.execute_sequence("finger_open_sequence")
                self.send_trajectory_to_mujoco(trajectory)
                time.sleep(2)

            elif phase_name == "return_home":
                # 返回初始位置
                trajectory = self.interpolate_trajectory(
                    self.current_position, self.initial_position
                )
                self.send_trajectory_to_mujoco(trajectory)
                self.current_position = self.initial_position

            self.phase_completed = True

        except Exception as e:
            logger.error(f"阶段 {phase_name} 执行失败: {e}")
            self.send_response(
                MessageType.MOTION_COMPLETED, {"success": False, "error": str(e)}
            )

    def handle_message(self, message: Dict[str, Any]):
        """处理消息"""
        msg_type = message.get("type")
        data = message.get("data", {})

        if msg_type == MessageType.PLAN_MOTION and self.state == SystemState.IDLE:
            self.state = SystemState.PLANNING_MOTION
            self.approach_target_pose = data.get("target_pose")
            self.current_phase = 0
            self.phase_completed = False

        elif msg_type == MessageType.EXECUTE_MOTION and self.state == SystemState.IDLE:
            self.state = SystemState.EXECUTING_MOTION
            self.current_phase = 0
            self.phase_completed = False

    def update(self):
        """更新逻辑"""
        if self.state == SystemState.PLANNING_MOTION:

            self.approach_target_joints = self.solve_inverse_kinematics(
                self.approach_target_pose
            )
            logger.error(f"self.approach_target_joints:{self.approach_target_joints}")
            if "deliver_target" in SEQUENCE_CONFIG:
                delivery_target_pose = SEQUENCE_CONFIG["deliver_target"]
                self.delivery_target_joints = self.solve_inverse_kinematics(
                    delivery_target_pose
                )
                logger.error(
                    f"self.delivery_target_joints:{self.delivery_target_joints}"
                )
            self.send_response(MessageType.PLAN_COMPLETED, {"success": True})
            # 规划完成，开始执行
            self.state = SystemState.EXECUTING_MOTION
            self.phase_completed = False

        elif self.state == SystemState.EXECUTING_MOTION:
            if not self.phase_completed:
                self.execute_current_phase()
            else:
                # 当前阶段完成，进入下一阶段
                self.current_phase += 1
                self.phase_completed = False

                if self.current_phase >= len(self.task_phases):
                    # 所有阶段完成
                    logger.info("运动执行完成")
                    self.send_response(MessageType.MOTION_COMPLETED, {"success": True})
                    self.state = SystemState.IDLE
                else:
                    # 继续下一阶段
                    time.sleep(0.5)  # 阶段间短暂延时


if __name__ == "__main__":
    system = JointControllerSystem()
    system.run()
