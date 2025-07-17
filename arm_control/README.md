# 机械臂智能抓取系统

一个基于MuJoCo仿真、BlenderProc渲染、FoundationPose检测和逆运动学求解的完整机械臂抓取系统。

## 系统架构

```
┌─────────────────┐    ┌─────────────────┐    ┌─────────────────┐
│   MuJoCo仿真    │◄──►│   主控制器      │◄──►│  检测模块       │
│                 │    │                 │    │                 │
│ - 物理仿真      │    │ - 状态管理      │    │ - FoundationPose│
│ - 关节控制      │    │ - 任务调度      │    │ - 位姿估计      │
│ - 相机渲染      │    │ - 运动规划      │    │ - 目标检测      │
└─────────────────┘    └─────────────────┘    └─────────────────┘
         │                       │                       │
         │              ┌─────────────────┐              │
         └──────────────►│  BlenderProc    │◄─────────────┘
                         │                 │
                         │ - 场景渲染      │
                         │ - 深度图生成    │
                         │ - 图像合成      │
                         └─────────────────┘
```

## 主要组件

### 1. 主控制器 (main_controller.py)
- **功能**: 整个系统的核心调度器
- **职责**: 
  - 管理系统状态机
  - 协调各组件通信
  - 执行任务流程
  - 处理异常和错误恢复

### 2. MuJoCo仿真器 (mujoco_main_updated.py)
- **功能**: 物理仿真和机械臂控制
- **职责**:
  - 运行物理仿真
  - 接收关节角度命令
  - 渲染相机图像
  - 发送相机位姿数据

### 3. BlenderProc渲染器 (blender_main.py)
- **功能**: 高质量场景渲染
- **职责**:
  - 接收相机位姿
  - 渲染RGB和深度图
  - 提供检测用图像数据

### 4. 检测适配器 (detection_adapter.py)
- **功能**: 目标检测和位姿估计
- **职责**:
  - 封装FoundationPose算法
  - 处理检测命令
  - 返回目标位姿结果

### 5. 逆运动学求解器 (jaka_ik.py)
- **功能**: 关节角度计算
- **职责**:
  - 将目标位姿转换为关节角度
  - 处理运动学约束
  - 优化求解路径

## 快速开始

### 1. 环境准备

```bash
# 安装依赖
pip install mujoco
pip install blenderproc
pip install pinocchio
pip install trimesh
pip install opencv-python
pip install numpy
pip install scipy
pip install pyyaml

# 确保有以下目录结构
your_project/
├── main_controller.py
├── mujoco_main_updated.py
├── blender_main.py
├── detection_adapter.py
├── jaka_ik.py
├── launch_system.py
├── system_config.yaml
├── jaka_description/
│   ├── urdf/
│   └── meshes/
├── jaka_description_mj/
│   └── main.xml
├── demo_data/
│   └── drone_picture_2/
│       └── mesh/
│           └── planex3.obj
└── scene_1.blend
```

### 2. 配置文件设置

编辑 `system_config.yaml` 根据你的环境调整路径和参数：

```yaml
# 关键路径配置
mujoco:
  model_file: "./jaka_description_mj/main.xml"

blender:
  scene_file: "scene_1.blend"

detection:
  mesh_file: "./demo_data/drone_picture_2/mesh/planex3.obj"

inverse_kinematics:
  urdf_file: "./jaka_description/urdf/fr3.urdf"
  mesh_directory: "./jaka_description"
```

### 3. 系统启动

#### 方式一：一键启动所有组件
```bash
python launch_system.py
```

#### 方式二：分别启动组件
```bash
# 终端1: 启动MuJoCo仿真
python mujoco_main_updated.py

# 终端2: 启动BlenderProc渲染器
python blender_main.py

# 终端3: 启动检测适配器
python detection_adapter.py

# 终端4: 启动主控制器
python main_controller.py
```

### 4. 创建测试客户端
```bash
# 创建测试客户端
python launch_system.py --create_test_client

# 触发目标检测
python test_client.py detect

# 监控系统状态
python test_client.py monitor
```

## 系统工作流程

### 完整抓取流程

1. **初始化阶段**
   ```
   IDLE → INITIALIZING → WAITING_FOR_DETECTION
   ```

2. **检测阶段**
   ```
   WAITING_FOR_DETECTION → DETECTING → DETECTION_SUCCESS
   ```
   - MuJoCo渲染相机图像
   - BlenderProc生成对应深度图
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

## 通信协议

### UDP端口分配
- **12345**: MuJoCo控制命令接收
- **12346**: BlenderProc相机位姿接收  
- **12347**: 检测命令发送
- **12348**: 检测结果接收
- **12349**: 系统状态广播

### 消息格式

