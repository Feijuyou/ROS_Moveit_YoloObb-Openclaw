# Moveit2YoloObb

基于 ROS2 + MoveIt2 + YOLOv8-OBB 的机械臂视觉抓取仿真项目，在 Gazebo 中使用 Panda 协作机器人实现对任意朝向物体的检测、定位与抓取。

> 本项目基于 [laoxue888/Moveit2YoloObb](https://github.com/laoxue888/Moveit2YoloObb) 改进而来，原项目采用 [MIT 协议](LICENSE)。

## 功能特性

- OBB 旋转目标检测：YOLOv8-OBB 模型推理，支持任意朝向物体的精确检测
- 2D 到 3D 坐标转换：通过相机内参和 TF 坐标变换，将像素级旋转框投影到桌面平面，获取物体的 3D 位置和偏航角
- 完整 Pick-and-Place 流程：基于 pymoveit2 实现接近 → 抓取 → 抬升 → 放置的全自动抓取
- 自定义 ROS2 消息接口：`Target3D.msg` 和 `TargetArray3D.msg`，结构化携带物体类别、3D 坐标和朝向角

## 系统架构

```
[Gazebo 仿真相机] → [yolov8_obb_publisher] → /Yolov8_Inference
                                                    ↓
                                         [detection_to_3d]  ← TF (camera→world)
                                                    ↓
                                      /target_point  +  /targets
                                                    ↓
                                       [arm_control_from_UI]
                                                    ↓
                                        MoveIt2 → Panda 机械臂
```

- **yolov8_obb**: YOLOv8-OBB 模型推理，发布旋转框检测结果
- **yolov8_obb_msgs**: ROS2 自定义消息接口定义
- **detection_to_3d**: 像素坐标 → 3D 世界坐标（射线-平面求交）
- **arm_control_from_UI**: 接收 `/pick_target` 指令，执行抓取放置
- **panda_moveit_config**: Panda 机械臂的 MoveIt2 运动规划配置 + Gazebo 仿真启动
- **robot_description**: 机器人及相机 URDF/Xacro 模型

## 环境要求

- Ubuntu 22.04
- ROS2 humble
- Gazebo classic
- MoveIt2
- Python 3.12+
- NVIDIA GPU

## 快速开始

### 1. 创建开发环境


# 安装 MoveIt2 及相关功能包
sudo apt install ros-${ROS_DISTRO}-moveit* -y
sudo apt install ros-${ROS_DISTRO}-ros-gz -y
sudo apt install ros-${ROS_DISTRO}-gz-ros2-control -y
sudo apt install ros-${ROS_DISTRO}-controller-manager -y
sudo apt install ros-${ROS_DISTRO}-joint-trajectory-controller -y
sudo apt install ros-${ROS_DISTRO}-joint-state-broadcaster -y

# 安装 Python 依赖
pip install -r requirements.txt --break-system-packages
```

### 2. 编译

```bash
cd ros2_project
colcon build
```

### 3. 运行

终端 A — 启动 Gazebo 仿真 + MoveIt2：
```bash
cd ros2_project
source install/setup.bash
ros2 launch panda_moveit_config gazebo.launch.py
```

终端 B — 启动 YOLOv8-OBB 检测 + 3D 坐标转换：
```bash
cd ros2_project
source install/setup.bash
ros2 launch yolov8_obb yolov8_obb.launch.py
```

运行后，通过 `/pick_target` 话题发布目标编号即可触发抓取。

## 致谢

- 原项目作者 [laoxue888](https://github.com/laoxue888) 提供的基础框架
- [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics) — OBB 旋转目标检测
- [MoveIt2](https://moveit.ros.org/) — 运动规划框架
- [pymoveit2](https://github.com/AndrejOrsula/pymoveit2) — MoveIt2 Python 绑定

## 协议

本项目基于原项目 [MIT 协议](LICENSE) 继续开源。Copyright (c) 2025 DimensionalEngineer, (c) 2026 Feijuyou.
