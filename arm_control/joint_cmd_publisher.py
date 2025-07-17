
import time
import numpy as np
from typing import Dict, Any, List

from base import SubSystemBase, MessageType, SystemState, logger, SEQUENCE_CONFIG

from jaka_ik import IKCore

class JointPublisherSystem(SubSystemBase):
    """关节控制器"""
    def __init__(self):
        super().__init__("joint_publisher", 12349)
        self.executing = False
        self.data = None

        self.config = SEQUENCE_CONFIG

        self.joint_num = 6
        self.num_steps = 20
        self.ik_solver = IKCore()
        self.joint_names = [f"joint{i+1}" for i in range(self.joint_num)]
        self.init_joint_cmd = {}
        self.last_joint_cmd = {}
        for i, name in enumerate(self.joint_names):
            self.init_joint_cmd[name] = 0
        

        
    def handle_message(self, message):
        msg_type = message.get("type")
        self.data = message.get("data", {})
        
        if msg_type == MessageType.PLAN_MOTION and self.state == SystemState.IDLE:
            self.state = SystemState.PLANNING_MOTION
            self.executing = True
        
        if msg_type == MessageType.IDLE:
            self.state = SystemState.IDLE
            self.executing = False
            

            
    def update(self):
        if self.executing and self.state == SystemState.PLANNING_MOTION and self.data is not None:
            transform = np.array(self.data["transform"])
            pos = transform[:3, 3]
            rot = transform[:3, :3]
            q_solved, success, error_norm = self.ik_solver.solve_ik(pos=pos, rot=rot)
            target_pos = {}
            for i, name in enumerate(self.joint_names):
                target_pos[name] = q_solved[i]
            self.last_joint_cmd = target_pos

            trajectory = self.interpolate_joints(initial_pos=self.init_joint_cmd, target_pos=target_pos, num_steps=20)
            for joint_cmd in trajectory:
                self.send_to_main(message_type=MessageType.MOVE_TO_TARGET,
                                  data=joint_cmd,
                                  send_port=12345)
                
            self.state = SystemState.GRASPING

        if self.state == SystemState.GRASPING:
            trajectory = self.execute_sequence(sequence_name="finger_close_sequence")
            for joint_cmd in trajectory:
                self.send_to_main(message_type=MessageType.MOVE_TO_TARGET,
                                  data=joint_cmd,
                                  send_port=12345)
                
            self.state = SystemState.DELIVERING
        
        if self.state==SystemState.DELIVERING:
            deliver_target_T = np.array(self.config["deliver_target"])
            rot = deliver_target_T[:3, :3]
            pos = deliver_target_T[:3, 3]
            q_solved, success, error_norm = self.ik_solver.solve_ik(pos=pos, rot=rot)
            target_pos = {}
            for i, name in enumerate(self.joint_names):
                target_pos[name] = float(q_solved[i])
            self.last_joint_cmd = target_pos

            trajectory = self.interpolate_joints(initial_pos=self.init_joint_cmd, target_pos=target_pos, num_steps=20)
            for joint_cmd in trajectory:
                self.send_to_main(message_type=MessageType.MOVE_TO_TARGET,
                                  data=joint_cmd,
                                  send_port=12345)
                
            self.state = SystemState.PLACING_BATTERY
        
        if self.state == SystemState.PLACING_BATTERY:
            sequences = ["gripper_close_sequence", "slide_rod_extend_sequence", "slide_rod_retract_sequence", "gripper_open_sequence", "finger_open_sequence"]
            for seq_name in sequences:
                trajectory = self.execute_sequence(sequence_name=seq_name)
                for joint_cmd in trajectory:
                    self.send_to_main(message_type=MessageType.MOVE_TO_TARGET,
                                    data=joint_cmd,
                                    send_port=12345)
            self.state = SystemState.RESETTING
        
        if self.state == SystemState.RESETTING:
            trajectory = self.interpolate_joints(initial_pos=self.last_joint_cmd,
                                                 target_pos=self.init_joint_cmd,
                                                 num_steps=20)
            for joint_cmd in trajectory:
                    self.send_to_main(message_type=MessageType.MOVE_TO_TARGET,
                                    data=joint_cmd,
                                    send_port=12345)
            self.state = SystemState.IDLE


    def interpolate_joints(self, initial_pos: Dict[str, float], 
                          target_pos: Dict[str, float], 
                          num_steps: int) -> List[Dict[str, float]]:
        """插值计算关节轨迹"""
        trajectory = []
        # 计算步长
        step_sizes = {}
        for joint in initial_pos:
            if joint in target_pos:
                step_sizes[joint] = float((target_pos[joint] - initial_pos[joint]) / num_steps)
            else:
                step_sizes[joint] = 0
                
        # 生成轨迹点
        current_pos = initial_pos.copy()
        for step in range(num_steps + 1):
            trajectory.append(current_pos.copy())
            
            # 更新当前位置
            for joint in current_pos:
                if joint in step_sizes:
                    current_pos[joint] += float(step_sizes[joint])
                    
        return trajectory
        
    def execute_sequence(self, sequence_name: str) -> bool:
        """执行单个动作序列"""
        if sequence_name not in self.config:
            logger.error(f"Sequence '{sequence_name}' not found in config")
            return False
            
        sequence = self.config[sequence_name]
        self.current_sequence = sequence_name
        
        logger.info(f"🎯 Executing sequence: {sequence_name}")
        logger.info(f"📝 Description: {sequence.get('description', 'No description')}")
        
        # 获取序列参数
        initial_pos = sequence.get('initial_positions', {})
        target_pos = sequence.get('target_positions', {})
        num_steps = sequence.get('num_steps', 20)

        initial_pos = self.convert_numpy_to_float(initial_pos)
        target_pos = self.convert_numpy_to_float(target_pos)

        if not initial_pos or not target_pos:
            logger.error(f"Invalid sequence configuration for {sequence_name}")
            return []
            
        # 生成轨迹
        trajectory = self.interpolate_joints(initial_pos, target_pos, num_steps)

        return trajectory
    
    def convert_numpy_to_float(self, joint_dict: Dict[str, Any]) -> Dict[str, float]:
        """将numpy类型转换为标准Python float类型"""
        converted = {}
        for joint, value in joint_dict.items():
            if isinstance(value, np.float64):
                converted[joint] = float(value)
            else:
                converted[joint] = value
        return converted
        

if __name__ == "__main__":
    joint_publisher = JointPublisherSystem()
    joint_publisher.run()