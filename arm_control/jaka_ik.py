import numpy as np
import pinocchio as pin
from pinocchio.robot_wrapper import RobotWrapper
from pinocchio.visualize import MeshcatVisualizer
import os.path as osp
import time

import numpy as np
import mujoco
import os.path as osp
import time
from scipy.spatial.transform import Rotation as R


class MjIKCore:
    def __init__(
        self,
        xml_path: str,
        target_frame_name,
        visualize=True,
    ):
        """
        基于MuJoCo的逆运动学求解器

        Args:
            xml_path: MuJoCo XML文件路径
            target_frame_name: 目标site名称
            it_max: 最大迭代次数
            eps: 收敛阈值
            dt: 时间步长
            damp: 阻尼系数
            visualize: 是否启用可视化
        """
        self.xml_path = xml_path
        self.target_frame_name = target_frame_name
        self.visualize = visualize

        # 加载MuJoCo模型
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)

        # 获取目标site ID
        try:
            self.FRAME_ID = self.model.site(target_frame_name).id
        except:
            print(f"警告: 找不到site '{target_frame_name}', 使用site 0")
            self.FRAME_ID = 0

        # 获取关节信息
        self.joint_limits = [
            [-3.052, 3.052],
            [-4.622, 1.482],
            [-2.616, 2.616],
            [-4.622, 1.482],
            [-3.052, 3.052],
            [-3.052, 3.052],
        ]

        self.joint_limits = np.array(self.joint_limits)
        self.n_joints = len(self.joint_limits)

        # 初始化关节角度
        self.q = None
        self.set_initial_configuration()

        # 初始化可视化
        if visualize:
            self.init_viewer()

        print(f"MuJoCo IK求解器初始化完成")
        print(f"关节数量: {self.n_joints}")
        print(f"目标site: {target_frame_name} (ID: {self.FRAME_ID})")

    def init_viewer(self):
        """初始化可视化器"""
        # 可视化设置
        if self.visualize:
            try:
                import mujoco.viewer

                self.viewer = mujoco.viewer.launch_passive(self.model, self.data)
            except:
                print("可视化启动失败，继续求解...")
                self.visualize = False

    def set_initial_configuration(self):
        """设置初始配置"""
        # 使用关节限制的中点作为初始配置
        if len(self.joint_limits) > 0:
            self.q = np.mean(self.joint_limits, axis=1)
        else:
            self.q = np.zeros(self.model.nq)

        # 确保关节角度在限制范围内
        self.q = np.clip(self.q, self.joint_limits[:, 0], self.joint_limits[:, 1])

    def se3_to_pose(self, position, rotation_matrix):
        """
        将位置和旋转矩阵转换为SE3格式

        Args:
            position: 位置向量 (3,)
            rotation_matrix: 旋转矩阵 (3x3)

        Returns:
            pose: 包含位置和旋转的字典
        """
        return {"position": np.array(position), "rotation": np.array(rotation_matrix)}

    def get_current_pose(self):
        """
        获取当前末端执行器位姿

        Returns:
            pose: 当前位姿
        """
        # 前向运动学
        mujoco.mj_forward(self.model, self.data)
        self.viewer.sync()

        # 获取site位置和方向
        position = self.data.site_xpos[self.FRAME_ID].copy()
        rotation_matrix = self.data.site_xmat[self.FRAME_ID].reshape(3, 3).copy()

        return self.se3_to_pose(position, rotation_matrix)
    
    def forward_kinematics(self, q):
        """
        正运动学计算

        Args:
            q: 关节角度数组

        Returns:
            pose: 末端执行器位姿
        """
        if len(q) != self.n_joints:
            raise ValueError(f"关节角度数量不匹配: 期望{self.n_joints}, 实际{len(q)}")

        # 设置关节角度
        self.data.qpos[: self.n_joints] = q

        # 前向运动学
        mujoco.mj_forward(self.model, self.data)

        # 获取site位置和方向
        position = self.data.site_xpos[self.FRAME_ID].copy()
        rotation_matrix = self.data.site_xmat[self.FRAME_ID].reshape(3, 3).copy()

        return position, rotation_matrix



class IKCore:
    def __init__(
        self,
        urdf_path: str,
        mesh_dir: str,
        target_frame_name,
        it_max=2000,
        eps=1e-4,
        dt=1e-1,
        damp=1e-12,
        visualize=False,
    ):
        self.robot = RobotWrapper.BuildFromURDF(urdf_path, package_dirs=mesh_dir)
        self.FRAME_ID = self.robot.model.getFrameId(target_frame_name)
        self.IT_MAX = it_max
        self.eps = eps
        self.DT = dt
        self.damp = damp
        self.q = None
        self.target_frame_name = target_frame_name
        
        # 获取关节信息
        self.joint_limits = np.array([
            [-3.052, 3.052],
            [-4.622, 1.482],
            [-2.616, 2.616],
            [-4.622, 1.482],
            [-3.052, 3.052],
            [-3.052, 3.052],
        ])
        
        self.n_joints = len(self.joint_limits)
        self.set_initial_configuration()

        if visualize:
            self.visualize = True
            self.init_viewer()
        else:
            self.visualize = False

    def init_viewer(self):
        """初始化可视化器"""
        self.viewer = MeshcatVisualizer(
            self.robot.model, self.robot.collision_model, self.robot.visual_model
        )
        self.viewer.initViewer(open=True)
        self.viewer.loadViewerModel(color=[0.5, 0.5, 0.5, 1.0])
        self.viewer.display(self.q)

    def set_initial_configuration(self):
        """设置初始配置"""
        self.q = pin.neutral(self.robot.model)

    def forward_kinematics(self, q):
        """
        正运动学计算
        
        Args:
            q: 关节角度向量
            
        Returns:
            pose: SE3位姿对象
            position: 位置向量
            rotation: 旋转矩阵
        """
        if len(q) != self.n_joints:
            raise ValueError(f"关节角度数量不匹配: 期望{self.n_joints}, 实际{len(q)}")
        
        # 确保q是正确的维度
        if len(q) != self.robot.model.nq:
            q_full = pin.neutral(self.robot.model)
            q_full[:len(q)] = q
        else:
            q_full = q
            
        # 计算正运动学
        pin.forwardKinematics(self.robot.model, self.robot.data, q_full)
        pin.updateFramePlacements(self.robot.model, self.robot.data)
        
        # 获取末端执行器位姿
        pose = self.robot.data.oMf[self.FRAME_ID]
        position = pose.translation
        rotation = pose.rotation
        
        return position, rotation

    def random_joint_angles(self):
        """
        生成随机关节角度（在关节限制范围内）
        
        Returns:
            q: 随机关节角度数组
        """
        q_random = np.random.uniform(
            self.joint_limits[:, 0],
            self.joint_limits[:, 1]
        )
        return q_random

    def solve_ik(self, pos, rot, use_multiple_attempts=True):
        """
        求解逆运动学
        
        Args:
            goal_pose: 目标位姿 (SE3对象)
            use_multiple_attempts: 是否使用多次尝试策略
            
        Returns:
            q: 关节角度解
            success: 是否成功
            err_norm: 最终误差范数
        """
        goal_pose = pin.SE3(rot, pos)
        if use_multiple_attempts:
            return self._solve_ik_multiple_attempts(goal_pose)
        else:
            return self._solve_ik_single_attempt(goal_pose)

    def _solve_ik_single_attempt(self, goal_pose):
        """单次尝试求解逆运动学"""
        success = False
        best_error = float('inf')
        best_q = self.q.copy()
        
        # 误差历史记录
        error_history = []
        stagnation_threshold = 50
        
        for j in range(self.IT_MAX):
            pin.forwardKinematics(self.robot.model, self.robot.data, self.q)
            pin.updateFramePlacements(self.robot.model, self.robot.data)

            dMf = goal_pose.actInv(self.robot.data.oMf[self.FRAME_ID])  # in world frame
            err = pin.log(dMf).vector  # in world frame
            err_norm = np.linalg.norm(err)
            
            # 记录最佳结果
            if err_norm < best_error:
                best_error = err_norm
                best_q = self.q.copy()
            
            if err_norm < self.eps:
                success = True
                break

            # 计算雅可比矩阵
            J = pin.computeFrameJacobian(
                self.robot.model, self.robot.data, self.q, self.FRAME_ID
            )
            
            # 检查雅可比矩阵奇异性
            u, s, vh = np.linalg.svd(J)
            condition_number = s[0] / s[-1] if s[-1] > 1e-12 else float('inf')
            
            if condition_number > 1e6:
                # 如果接近奇异，增加阻尼
                current_damp = self.damp * condition_number / 1e6
            else:
                current_damp = self.damp

            # 更新关节角度
            try:
                v = -J.T.dot(np.linalg.solve(J.dot(J.T) + current_damp * np.eye(6), err))
            except np.linalg.LinAlgError:
                # 如果矩阵奇异，使用伪逆
                v = -np.linalg.pinv(J).dot(err)
            
            # 限制速度大小
            v_norm = np.linalg.norm(v)
            if v_norm > 1.0:
                v = v / v_norm
            
            self.q = pin.integrate(self.robot.model, self.q, v * self.DT)
            
            # 应用关节限制
            self.q[:self.n_joints] = np.clip(
                self.q[:self.n_joints], 
                self.joint_limits[:, 0], 
                self.joint_limits[:, 1]
            )
            
            # 检查是否停滞
            error_history.append(err_norm)
            if len(error_history) > stagnation_threshold:
                error_history.pop(0)
                if len(error_history) == stagnation_threshold:
                    error_change = abs(error_history[-1] - error_history[0])
                    if error_change < self.eps / 100:
                        print(f"检测到停滞，误差变化: {error_change:.8f}")
                        break
            
            # 打印进度
            if j % 200 == 0:
                print(f"迭代 {j}: 误差 = {err_norm:.6f}, 条件数 = {condition_number:.2e}")

        # 使用最佳结果
        self.q = best_q
        self.q = pin.normalize(self.robot.model, self.q)

        if self.visualize:
            self.viewer.display(self.q)

        return self.q.copy(), success, best_error

    def _solve_ik_multiple_attempts(self, goal_pose):
        """多次尝试求解逆运动学"""
        print("使用多次尝试策略求解逆运动学...")
        
        # 不同的初始配置策略
        initial_configs = []
        
        # 1. 当前配置
        initial_configs.append(self.q.copy())
        
        # 2. 中性配置
        initial_configs.append(pin.neutral(self.robot.model))
        
        # 3. 随机配置
        for _ in range(3):
            q_random = pin.neutral(self.robot.model)
            q_random[:self.n_joints] = self.random_joint_angles()
            initial_configs.append(q_random)
        
        # 4. 零配置
        initial_configs.append(np.zeros(self.robot.model.nq))

        best_solution = None
        best_error = float('inf')
        best_success = False

        for attempt, initial_q in enumerate(initial_configs):
            print(f"尝试 {attempt + 1}/{len(initial_configs)}")
            
            # 设置初始配置
            self.q = initial_q.copy()
            
            # 单次尝试求解
            q_solution, success, error_norm = self._solve_ik_single_attempt(goal_pose)
            
            print(f"  结果: 成功={success}, 误差={error_norm:.6f}")
            
            # 记录最佳结果
            if success and error_norm < best_error:
                best_solution = q_solution.copy()
                best_error = error_norm
                best_success = True
                print(f"  ✅ 找到更好的解!")
                
                # 如果误差足够小，可以提前结束
                if error_norm < self.eps / 10:
                    break
            elif not best_success and error_norm < best_error:
                best_solution = q_solution.copy()
                best_error = error_norm

        # 使用最佳结果
        if best_solution is not None:
            self.q = best_solution
            return best_solution, best_success, best_error
        else:
            return self.q.copy(), False, best_error

    def test_forward_inverse_kinematics(self, visualize=True):
        """
        测试正运动学和逆运动学的一致性
        
        Args:
            visualize: 是否显示可视化
            
        Returns:
            results: 测试结果字典
        """
        print("🧪 开始正运动学和逆运动学一致性测试...")
        
        # 1. 生成随机关节角度
        q_original = self.random_joint_angles()
        q_original = np.zeros(6)
        print(f"🎲 原始随机关节角度: {q_original}")
        
        # 2. 正运动学计算末端位姿
        pose_from_fk, position, rotation = self.forward_kinematics(q_original)
        print(f"📍 正运动学计算的末端位置: {position}")
        print(f"🔄 正运动学计算的末端方向:\n{rotation}")
        
        # 3. 使用逆运动学求解相同的位姿
        print("\n🔍 开始逆运动学求解...")
        
        # 保存原始配置
        original_q = self.q.copy()
        
        # 重新设置初始配置（避免从相同点开始）
        self.set_initial_configuration()
        
        start_time = time.time()
        q_solved, success, error_norm = self.solve_ik(pose_from_fk)
        solve_time = time.time() - start_time
        
        results = {
            'q_original': q_original,
            'q_solved': q_solved,
            'pose_target': pose_from_fk,
            'success': success,
            'error_norm': error_norm,
            'solve_time': solve_time
        }
        
        if success:
            print(f"✅ 逆运动学求解成功!")
            print(f"🔧 求解的关节角度: {q_solved[:self.n_joints]}")
            print(f"📊 最终误差: {error_norm:.6f}")
            print(f"⏱️  求解时间: {solve_time:.3f}s")
            
            # 4. 验证求解的关节角度
            pose_from_solved, pos_solved, rot_solved = self.forward_kinematics(q_solved[:self.n_joints])
            
            # 计算位置和方向误差
            position_error = np.linalg.norm(pos_solved - position)
            rotation_error = np.linalg.norm(rot_solved - rotation)
            
            print(f"\n📊 验证结果:")
            print(f"   位置误差: {position_error:.6f}")
            print(f"   方向误差: {rotation_error:.6f}")
            
            # 关节角度差异
            joint_angle_diff = np.linalg.norm(q_solved[:self.n_joints] - q_original)
            print(f"   关节角度差异: {joint_angle_diff:.6f}")
            
            results.update({
                'pose_solved': pose_from_solved,
                'position_error': position_error,
                'rotation_error': rotation_error,
                'joint_angle_diff': joint_angle_diff
            })
            
            if position_error < 1e-3 and rotation_error < 1e-2:
                print("✅ 一致性测试通过!")
            else:
                print("⚠️  一致性测试存在较大误差")
        else:
            print(f"❌ 逆运动学求解失败! 最终误差: {error_norm:.6f}")
            print(f"⏱️  求解时间: {solve_time:.3f}s")
        
        # 恢复原始配置
        self.q = original_q
        
        return results

    def get_joint_names(self):
        """获取关节名称"""
        joint_names = []
        for i in range(self.robot.model.njoints):
            joint_names.append(self.robot.model.names[i])
        return joint_names

    def print_model_info(self):
        """打印模型信息"""
        print("=" * 50)
        print("Pinocchio模型信息")
        print("=" * 50)
        print(f"模型名称: {self.robot.model.name}")
        print(f"关节数量: {self.robot.model.njoints}")
        print(f"自由度: {self.robot.model.nq}")
        print(f"目标frame: {self.target_frame_name} (ID: {self.FRAME_ID})")
        print(f"关节限制:\n{self.joint_limits}")


def test_fk():
    """主函数"""

    urdf_path = osp.join(
        osp.dirname(__file__),
        "jaka_description",
        "urdf",
        "fr3.urdf",
    )
    mesh_path = osp.join(osp.dirname(__file__), "jaka_description")
    
    # 创建IK求解器
    ik_solver = IKCore(
        urdf_path=urdf_path, 
        mesh_dir=mesh_path, 
        target_frame_name="end_effector",
        visualize=False
    )
    random_q = ik_solver.random_joint_angles()
    # random_q = np.zeros(6)

    pin_fk_pos, pin_fk_rot = ik_solver.forward_kinematics(random_q)

    xml_path = osp.join(osp.dirname(__file__), "jaka_description","xml", "fr3.xml")

    # 创建IK求解器
    mj_fk_solver = MjIKCore(xml_path, target_frame_name="endpoint", visualize=False)

    mj_fk_pos, mj_fk_rot = mj_fk_solver.forward_kinematics(random_q)

    q_solved, success, error_norm = ik_solver.solve_ik(pos=mj_fk_pos, rot=mj_fk_rot)
    print(q_solved, success, error_norm)
    print(random_q)

    pos_err = np.linalg.norm(pin_fk_pos-mj_fk_pos)
    rot_err = np.linalg.norm(pin_fk_rot-mj_fk_rot)
    print(pos_err, rot_err)



if __name__ == "__main__":
    test_fk()

    