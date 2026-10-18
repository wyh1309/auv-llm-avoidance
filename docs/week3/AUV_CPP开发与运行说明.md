# AUV C++ 控制与模型运行说明

本文记录当前工作区已经完成的内容、验证结果、运行方式，以及继续接入仿真所需的工作。

## 工作区路径

- 工作区：`/home/yihan/auv_ws`
- 描述包：`/home/yihan/auv_ws/src/auv_description`
- C++ 控制包：`/home/yihan/auv_ws/src/auv_control`
- 本说明：`/home/yihan/auv_ws/docs/AUV_CPP开发与运行说明.md`

## 已完成内容

### `auv_description`

- 将 Xacro 引用的网格路径改为工作区中实际存在的 `meshes/AUV_visual_100k.STL`。
- 配置安装 `launch`、`urdf`、`meshes`、`config`、`worlds` 资源目录。
- 增加 `launch/display_auv.launch.py`，用于启动 `robot_state_publisher`、`joint_state_publisher_gui` 和 RViz。
- 增加 `config/auv.rviz`，默认显示 RobotModel 和 TF，Fixed Frame 为 `base_link`。
- 推进器位置和方向仍以 `urdf/auv.xacro` 为模型依据；`config/thrusters.yaml` 保留为参数记录。

### `auv_control`

- 新建 ROS 2 C++ 包，程序入口为 `src/thruster_allocator.cpp`。
- 订阅 `/cmd_vel`（`geometry_msgs/msg/Twist`）。
- 使用 Xacro 中 8 个推进器的位置和轴向构造力/力矩分配矩阵，以最小二乘方式计算推力。
- 发布 `/thruster_1/thrust` 至 `/thruster_8/thrust`（`std_msgs/msg/Float64`）。
- 支持调整 surge、sway、heave、roll、pitch、yaw 增益和正反向推力限值。

## 构建

在工作区根目录执行：

```bash
cd /home/yihan/auv_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 运行方式

### 检查模型

```bash
cd /home/yihan/auv_ws
source install/setup.bash
ros2 launch auv_description display_auv.launch.py
```

RViz 使用 `base_link` 作为 Fixed Frame，并从 `robot_description` 显示模型。模型网格文件路径为：

```text
/home/yihan/auv_ws/src/auv_description/meshes/AUV_visual_100k.STL
```

### 运行 C++ 推力分配节点

在一个终端启动节点：

```bash
cd /home/yihan/auv_ws
source install/setup.bash
ros2 run auv_control thruster_allocator
```

在另一个终端发布测试指令：

```bash
cd /home/yihan/auv_ws
source install/setup.bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {z: 0.0}}'
```

查看输出话题及消息：

```bash
ros2 topic list -t
ros2 topic echo /thruster_1/thrust
```

已验证上述指令会在 `/thruster_1/thrust` 产生约 `1.7678` 的 `Float64` 输出，且八个推力输出话题均已注册。增益是初始调试值，不代表经过整机动力学标定；接入仿真或实物前应重新整定并验证方向、单位和限幅。

## 后续还需要完成

1. **Gazebo 仿真启动**：准备并安装 AUV 使用的 world 文件，编写 spawn/启动 launch，并确认所选 Gazebo 版本与 ROS 2 Humble 集成方式。
2. **推进器插件联调**：当前 Xacro 声明了 `libuuv_thruster_ros_plugin.so`，但本环境未发现该插件。需要安装或移植兼容 ROS 2 的插件，并核对插件订阅的话题名称和消息类型。目前 C++ 节点的 `/thruster_N/thrust` + `std_msgs/msg/Float64` 只验证了 ROS 2 内部收发，尚未证明能驱动 Gazebo 推进器。
3. **里程计与桥接**：确定仿真实际发布的 odometry/TF/传感器 topic，再配置 `ros_gz_bridge` 或相应 ROS 2 插件；桥接方向和消息类型应以最终仿真配置为准。
4. **定深控制**：确定深度来源（例如 odometry 的 Z 或压力传感器），增加深度设定值、PID、积分限幅及安全推力限制，并与 heave 控制接口联调。
5. **Nav2 适配**：待里程计、TF、传感器和控制接口稳定后，再配置 Nav2 的运动模型、速度限制和控制器参数。默认地面机器人配置不应直接用于 AUV。
6. **验证与标定**：验证 6 个自由度的推力方向、正反向推力上限、饱和行为和分配误差；必要时从 `thrusters.yaml` 自动生成分配矩阵，避免 YAML 与 C++ 内置几何数据不一致。

## 当前验证边界

- 已通过 `colcon build --symlink-install`。
- 已通过 Xacro 展开检查，确认 STL 引用和推进器关节存在。
- 已通过 ROS 2 launch 文件加载检查。
- 已完成 `/cmd_vel` 到推力 topic 的 ROS 2 收发 smoke test。
- 尚未启动 RViz/Gazebo 图形界面进行人工视觉验收；尚未验证 Gazebo 插件、桥接、定深 PID 或 Nav2。
