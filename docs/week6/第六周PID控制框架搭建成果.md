# 第六周 PID 控制框架搭建成果

更新时间：2026-10-29

## 1. 本周目标

根据第五周 PID 实施方案，开始搭建 AUV 的闭环控制软件框架。本周重点完成控制器、状态反馈、六维力/力矩接口和推进器分配之间的连接，**不进行 PID 参数整定**。

当前控制链路为：

```text
/cmd_vel + /odom
          |
          v
depth_attitude_controller
          |
     /cmd_wrench
          |
          v
thruster_allocator
          |
 /thruster_1..8/thrust
          |
    ros_gz_bridge
          |
   Gazebo Thruster x8
```

## 2. 已完成内容

### 2.1 新增 PID 控制器节点

新增文件：

```text
src/auv_control/src/depth_attitude_controller.cpp
src/auv_control/include/auv_control/pid.hpp
```

节点名称为 `depth_attitude_controller`，目前具备以下功能：

- 订阅 `/odom`，读取位置、姿态和速度反馈；
- 订阅 `/cmd_vel`，保留 surge/sway 开环指令；
- 计算深度、roll、pitch、yaw 四个控制环；
- 发布六维 `geometry_msgs/msg/Wrench` 到 `/cmd_wrench`；
- 预留净浮力前馈接口；
- 微分项使用 `/odom` 中的测量速度；
- yaw 误差归一化到 `[-pi, pi]`；
- `/odom` 超时后自动输出零 wrench；
- 反馈失效时清空积分项，避免恢复反馈后突发输出。

### 2.2 新增 PID 基础类

`pid.hpp` 提供通用 PID 计算结构，包含：

- 比例、积分和微分项；
- 输出上下限；
- 积分抗饱和；
- 控制器复位接口；
- 使用测量速度作为微分输入，避免设定值阶跃造成 derivative kick。

### 2.3 推进器分配接口改造

文件：`src/auv_control/src/thruster_allocator.cpp`

已完成：

- 输入由 `/cmd_vel` 改为 `/cmd_wrench`；
- 删除分配器内部原有的六轴固定增益；
- wrench 直接使用 N 和 N·m 作为单位；
- 保留 6×8 分配矩阵和 Eigen 最小二乘求解；
- 增加水平、垂向推进器逐路限幅；
- 增加等比例饱和缩放，尽量保持 wrench 方向；
- 发布 `/thrust_saturation`，用于观察推力缩放比例。

当前逐路限幅为：

| 推进器 | 类型 | 最小推力 | 最大推力 |
|---|---|---:|---:|
| 1、2、7、8 | 水平 | -28.0 N | 30.7 N |
| 3、4、5、6 | 垂向 | -14.2 N | 16.7 N |

这些数值仍属于模型估计值，后续需要通过推进器标定更新。

### 2.4 增加控制器参数文件

新增文件：`src/auv_control/config/controller.yaml`

参数文件预留了：

- 控制频率；
- 深度、roll、pitch、yaw 的 PID 参数；
- 各控制轴输出限幅；
- 目标深度和目标姿态；
- 净浮力前馈；
- `/odom` 超时时间；
- surge/sway 开环增益。

本周为避免把框架验证和参数整定混在一起，四个 PID 环的 `kp`、`ki`、`kd` 均暂设为 `0.0`。

### 2.5 接入 Gazebo 里程计反馈

在 `auv.xacro` 中加入 `OdometryPublisher` 插件：

```xml
<odom_frame>odom</odom_frame>
<robot_base_frame>base_link</robot_base_frame>
<odom_publish_frequency>50</odom_publish_frequency>
<dimensions>3D</dimensions>
```

在 `gz_thruster_bridge.yaml` 中增加 `/odom` 的 Gazebo 到 ROS 桥接：

```yaml
- ros_topic_name: "/odom"
  gz_topic_name: "/model/auv/odometry"
  ros_type_name: "nav_msgs/msg/Odometry"
  gz_type_name: "ignition.msgs.Odometry"
  direction: GZ_TO_ROS
```

第一阶段使用 Gazebo odometry 真值，目的是先验证控制器和动力学接口。后续再使用 IMU、压力传感器等真实传感器数据替换或对照真值反馈。

### 2.6 更新启动文件和依赖

`gazebo_auv_fortress.launch.py` 已加入 `depth_attitude_controller` 节点，并加载 `controller.yaml`。

同时更新了：

- `nav_msgs` 依赖；
- `depth_attitude_controller` 的 CMake 安装目标；
- 控制器参数目录的安装规则；
- `auv_control` 与 `auv_description` 的运行依赖关系。

## 3. 当前控制接口

### 输入接口

```text
/odom
类型：nav_msgs/msg/Odometry
方向：Gazebo -> ROS
```

```text
/cmd_vel
类型：geometry_msgs/msg/Twist
用途：当前仅提供 surge/sway 开环指令
```

### 控制器输出接口

```text
/cmd_wrench
类型：geometry_msgs/msg/Wrench
单位：force 为 N，torque 为 N·m
```

### 推进器输出接口

```text
/thruster_1/thrust ... /thruster_8/thrust
类型：std_msgs/msg/Float64
单位：N
```

### 饱和诊断接口

```text
/thrust_saturation
类型：std_msgs/msg/Float64
含义：等比例缩放系数，1.0 表示未发生饱和
```

## 4. 验证结果

### 4.1 ROS 包构建

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select auv_control auv_description
```

结果：`auv_control` 和 `auv_description` 均构建通过。

### 4.2 Xacro 展开

Xacro 可以正常展开，已确认生成结果中包含：

- 8 个推进器 revolute 螺旋桨关节；
- 8 个官方 Thruster 插件；
- OdometryPublisher 插件。

### 4.3 Launch 文件解析

`gazebo_auv_fortress.launch.py --show-args` 解析通过，控制器节点已经纳入启动流程。

### 4.4 代码检查

```bash
git diff --check
```

检查通过，当前没有发现空白字符错误。

## 5. 当前尚未完成的工作

本周只完成控制框架，以下工作尚未开始或尚未签核：

1. 确认 `/odom` 中线速度和角速度的坐标系语义；
2. 在水下 world 中启动整套系统并确认 `/odom` 稳定输出；
3. 验证 `/cmd_wrench` 到八路推进器输出的方向和单位；
4. 验证官方 Thruster 插件的实际推力响应；
5. 测量或确认净浮力前馈值；
6. 完成深度、roll、pitch、yaw 的 PID 参数整定；
7. 验证推进器饱和时的实际合力和合力矩误差；
8. 使用 IMU 和压力传感器替换或对照 odometry 真值；
9. 增加控制器和分配器的自动化测试。

## 6. 当前结论

本周已经完成了从“固定增益推力分配”向“六维 wrench 闭环控制”的软件接口迁移。现在的代码具备继续接入深度和姿态反馈的结构基础：

```text
状态反馈 -> PID 控制器 -> 六维 wrench -> 推进器分配 -> 官方 Thruster 插件
```

目前不能将本阶段描述为“PID 已完成”或“PID 已整定”。准确表述为：

> 已完成 AUV 深度/姿态 PID 控制框架、状态反馈接口和六维力/力矩分配接口的搭建，PID 参数尚未整定，闭环动力学验收尚未完成。
