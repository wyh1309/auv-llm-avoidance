# 第六周 PID 控制框架搭建成果

更新时间：2026-11-07

## 1. 本周目标

根据第五周 PID 实施方案，搭建 AUV 闭环控制框架并开展水下仿真初步联调。当前使用第五周给出的模型推导值作为临时 PID 初值；这些数值没有经过实测响应整定。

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

当前采用的临时模型初值：

| 参数 | 临时值 | 状态 |
|---|---:|---|
| 净正浮力前馈 | 2.3544 N | 模型估计，尚未实测校准 |
| 目标深度 | -2.0 m | 全浸没仿真目标 |
| 深度 PID | `kp=13.20, ki=0.5, kd=23.76` | 模型推导初值，尚未实测整定 |
| roll PID | `kp=0.50, ki=0, kd=0.71` | 模型推导初值，尚未实测整定 |
| pitch PID | `kp=1.00, ki=0, kd=1.19` | 模型推导初值，尚未实测整定 |
| yaw PID | `kp=0.83, ki=0.05, kd=0.89` | 模型推导初值，尚未实测整定 |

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

### 4.5 水下运行初步联调（2026-11-07）

- 在 `auv_underwater` 中以 `spawn_z=-2.0` 启动完整链路；控制器、分配器、bridge、OdometryPublisher 和 8 个官方 Thruster 插件均已启动。
- `/odom`、`/cmd_wrench`、`/thrust_saturation` 及八路推进器话题均可观测。
- 单次小幅 surge 指令产生 `force.x=1.0 N`，推进器输出非零，饱和缩放系数为 `1.0`。这验证了命令数据通路，不代表实际推进器推力已标定。
- 零 PID、零前馈对照中，模型从 `z=-2 m` 持续上浮，方向符合净正浮力模型。
- 使用模型推导的浮力前馈和深度 PID 后，短时结果从 `z≈-1.96 m` 回到 `z≈-2.02 m`，末段垂向速度约 `0.001 m/s`。未采集完整阶跃曲线，只作为冒烟测试结果。
- 偏航闭环未通过：观测到 `angular.z≈-2.49 rad/s` 的持续快速旋转。需先核对 odometry 速度语义、控制分配符号和 Thruster 实际响应，不通过盲目修改 PID 增益处理。

### 4.6 偏航单轴与闭环追踪（2026-11-08）

- 增加 launch 参数 `enable_controller`，默认关闭控制器；进行水下闭环测试时需显式传 `enable_controller:=true`。这样默认的 `auv_empty` 启动不会误用仅适用于水下模型的深度和浮力参数。
- 关闭 PID 后分别施加 `+0.1`、`-0.1 N·m` yaw wrench，观测到角速度响应符号分别为正、负；allocator 的 yaw 符号初步一致。该测试期间模型已因净浮力上浮，且未在全浸没稳定窗口采样，不能用于估算偏航增益。
- 闭环追踪确认参数服务器加载 `yaw.kp=0.83`、`yaw.kd=0.89`、`desired_yaw=0` 和 `net_buoyancy=2.3544`。在 `z≈-2.01 m` 时观察到 yaw wrench 约 `+1.90 N·m`、`angular.z≈-2.40 rad/s`；之后 wrench 约 `+0.32 N·m`，角速度仍约 `-2.43 rad/s`。
- 同一追踪中姿态四元数对应的 yaw 变化与 `/odom.twist.angular.z` 积分不一致。当前证据不足以判断是 OdometryPublisher 的角速度语义/数据、推进器动态响应还是其他模型因素；偏航 PID 暂不验收、不改增益，后续应记录同一时间戳下的 quaternion 和角速度，并用低幅、短时正负力矩重复测试。

## 5. 当前尚未完成的工作

以下工作尚未完成或尚未签核：

1. 确认 `/odom` 中线速度和角速度的坐标系语义；
2. 完成深度环完整阶跃响应和持续运行验收；
3. 验证六自由度 `/cmd_wrench` 到实际推进器响应的方向和量级；
4. 定位偏航快速旋转问题并完成偏航闭环验收；
5. 验证官方 Thruster 插件的实际推力响应；
6. 测量或确认净浮力前馈值；
7. 完成深度、roll、pitch、yaw 的 PID 参数整定；
8. 验证推进器饱和时的实际合力和合力矩误差；
9. 使用 IMU 和压力传感器替换或对照 odometry 真值；
10. 增加控制器和分配器的自动化测试。

## 6. 当前结论

本周已经完成了从“固定增益推力分配”向“六维 wrench 闭环控制”的软件接口迁移。现在的代码具备继续接入深度和姿态反馈的结构基础：

```text
状态反馈 -> PID 控制器 -> 六维 wrench -> 推进器分配 -> 官方 Thruster 插件
```

目前不能将本阶段描述为“PID 已完成”或“PID 已整定”。准确表述为：

> 已完成 AUV 深度/姿态 PID 控制框架、状态反馈接口和六维力/力矩分配接口搭建，并使用模型推导初值完成水下链路与定深初步验证；PID 参数尚未实测整定，偏航闭环和完整动力学验收尚未通过。
