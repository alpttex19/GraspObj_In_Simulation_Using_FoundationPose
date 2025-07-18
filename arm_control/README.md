# 机械臂智能抓取系统

一个基于MuJoCo仿真、BlenderProc渲染、FoundationPose检测和逆运动学求解的完整机械臂抓取系统。


## 主要组件及启动顺序

### 1. MuJoCo仿真器 (mujoco_main.py)
- **功能**: 物理仿真和机械臂控制
- **职责**:
  - 运行物理仿真
  - 接收关节角度命令
  - 渲染相机图像
  - 发送相机位姿数据
  ```bash
  python mujoco_main.py
  ```

### 2. BlenderProc渲染器 (blender_main.py)
- **功能**: 高质量场景渲染
- **职责**:
  - 接收相机位姿
  - 渲染RGB和深度图
  - 提供检测用图像数据
  ```bash
  blenderproc run blender_main.py
  ```

### 3. 检测适配器 (detection_system.py)
- **功能**: 目标检测和位姿估计
- **职责**:
  - 封装FoundationPose算法
  - 处理检测命令
  - 返回目标位姿结果
  ```bash
  python detection_adapter.py
  ```

### 4. 关节状态控制器 (joint_cmd_publisher.py)
- **功能**: 关节角度计算
- **职责**:
  - 将目标位姿转换为关节角度
  - 处理运动学约束
  - 优化求解路径
  ```bash
  python joint_cmd_publisher.py
  ```

### 5. 主控制器 (arm_controller.py)
- **功能**: 整个系统的核心调度器
- **职责**: 
  - 管理系统状态机
  - 协调各组件通信
  - 执行任务流程
  - 处理异常和错误恢复
  ```bash
  python arm_controller.py
  ```

### 对于整个系统，如果想重新开始，只需要重启 `mujoco_main.py, arm_controller.py` 即可。它会自动初始化场景位置，并开始工作。


## 快速开始

### 1. 环境准备
新建conda环境并安装依赖：
具体版本请看 `requirements.txt` 文件。

```bash
conda create -n arm_control python=3.10
# 安装依赖
pip install mujoco
pip install blenderproc
pip install pinocchio
pip install trimesh
pip install opencv-python
pip install numpy
pip install scipy
pip install pyyaml
```
### 2. 安装foundationpose docker
https://github.com/NVlabs/FoundationPose.git


### 完整抓取流程

1. **初始化阶段**
   ```
   IDLE → INITIALIZING → WAITING_FOR_CAPTURE_IMAGE
   ```
2. **捕获阶段**
   ```
   WAITING_FOR_CAPTURE_IMAGE → CAPTURING_IMAGE → IMAGE_CAPTURED
   ```
   - MuJoCo渲染相机图像
   - BlenderProc生成对应深度图
   - 发送捕获图像到检测系统

2. **检测阶段**
   ```
   WAITING_FOR_DETECTION → DETECTING → DETECTION_SUCCESS
   ```
   - 接收捕获图像
   - FoundationPose进行目标检测和位姿估计

3. **运动规划阶段**
   ```
   DETECTION_SUCCESS → PLANNING_MOTION → MOVING_TO_TARGET
   ```
   - 基于检测结果计算接近点
   - IK求解器计算关节角度
   - 生成平滑运动轨迹

4. **抓取阶段**
   ```
   REACHED_TARGET → PREPARING_GRASP → GRASPING → GRASP_SUCCESS
   ```
   - 执行手指张开序列
   - 精确定位到目标
   - 执行抓取动作序列

5. **投放阶段**
   ```
   GRASP_SUCCESS → MOVING_TO_DELIVERY → DELIVERING → DELIVERY_SUCCESS
   ```
   - 移动到预设投放点
   - 执行投放动作
   - 释放目标物体

6. **复位阶段**
   ```
   DELIVERY_SUCCESS → RESETTING → WAITING_FOR_DETECTION
   ```


