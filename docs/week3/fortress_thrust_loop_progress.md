# Fortress 推力闭环进度与验收

本文单独记录 ROS 2 Humble + Gazebo Fortress 的推力闭环实现状态、验收条件和操作命令。通用 C++ / RViz 说明仍见 `AUV_CPP开发与运行说明.md`。

## 当前进度

- 已新增 `auv_description/worlds/auv_empty.sdf`，加载 Fortress 的 `ApplyLinkWrench` 系统。
- 已新增 `auv_description/launch/gazebo_auv_fortress.launch.py`，启动 Fortress、发布 robot description、spawn 模型、推力 bridge、`thruster_allocator` 和 `thrust_to_wrench`。
- 已新增 `auv_description/config/gz_thruster_bridge.yaml`，将 8 路 ROS `std_msgs/msg/Float64` 推力桥接为 Gazebo `ignition.msgs.Double`，供调试观察。
- 已在 `auv_control` 中新增 `thrust_to_wrench`。它订阅 8 路推力，按推进器位置和轴向计算 `F = axis * thrust`、`tau = r x F`，再根据 `/world/auv_empty/pose/info` 中的模型姿态转换为世界坐标。
- `thrust_to_wrench` 直接使用 Ignition Transport 发布 `ignition.msgs.EntityWrench` 到 `/world/auv_empty/wrench/persistent`。本环境的 Humble `ros_gz_bridge` 不支持将 ROS `EntityWrench` 桥接成 Gazebo `EntityWrench`，因此 wrench 没有经过 ROS bridge。
- Fortress persistent wrench 会持续作用，且**多条 persistent wrench 是累加而不是替换**（已实测：1 kg 零重力探针，发 1 条得 0.9997 m/s²，发 3 条得 2.6433 m/s²）。因此每条新 wrench 之前必须先清除。推力输入停止更新超过 0.5 秒后，节点清除施力。
- **已修正的 bug：原先每个定时周期都「先 clear 再发 wrench」，实测只有约 1% 的指令力真正生效。** clear 和 wrench 走两个独立的 Ignition topic，没有跨 topic 顺序保证；clear 落在自己那条 wrench 之后就会把它抹掉，于是 50 Hz 的刷新等于每秒制造 50 次竞态。
  - 现象：`/cmd_vel linear.x=0.1` 下稳态速度只有 0.049 m/s，而理论值是 0.572 m/s；轨迹后段完美符合纯惯性滑行（`1/v` 对 t 线性，R² = 0.99992）。
  - 定位：杀掉 `thrust_to_wrench`，手工只发**一条** 4.94 N 的 persistent wrench 且不清除，稳态速度达到 0.5703 m/s（理论 0.5682 m/s），证实问题出在重复 clear。
  - 修法两条：① 按**机体系**指令判断是否需要重发（世界系会被俯仰振荡每周期扰动，门限形同失效）；② clear 与 wrench 分到**两个**定时周期发，使二者不可能竞态，代价是每次变化有一个周期（20 ms）的零力。
  - 另加姿态门限：机体指令不变但船体已转过约 5° 时也重发，限制缓存的世界系 wrench 的失配。
- world 固定为 `auv_empty`，插件目标模型名默认为 `auv`。launch 的 `model_name` 参数可覆盖转换节点的目标模型名；若修改 world 文件名称，需同步修改转换节点中的 `world_name` 默认值和对应 topic。
- Xacro 中 Classic 专用的 `libuuv_thruster_ros_plugin.so` 已移除。推力几何继续与 `thruster_allocator.cpp` 及 `config/thrusters.yaml` 对齐。

## 验证记录

- `colcon build --symlink-install --packages-select auv_control auv_description` 通过。
- Xacro 可展开，world 通过 `ign sdf -k`，launch 文件可加载。
- Fortress 6.18.0 启动时确认 `ApplyLinkWrench` 加载，并出现 persistent wrench 和 clear 订阅端点。
- `ros_gz_sim create` 成功生成 AUV；8 路推力 Float64-to-Double bridge 启动。
- 实测 `/world/auv_empty/pose/info` 有 `Pose_V` 数据；在持续 `/cmd_vel` 输入期间，`/world/auv_empty/wrench/persistent` 收到 `entity.name = auv` 且 force 非零的 `EntityWrench`。
- 已观察到模型 pose 变化。由于多次测试期间曾并行启动仿真，出现过重名模型，因此“单实例、单模型下的可控运动及停止后清除”仍需按下方流程做最终验收。
- 本次启动的 launch、Gazebo 和 ROS 测试进程均已停止。

### 重复 clear 竞态修正的实测数据（水下 world，水面航行）

命令 `/cmd_vel linear.x=0.1`，对应纵向合力约 4.94 N，
理论稳态速度 `sqrt(4.94 / 15.3) = 0.568 m/s`。

| 阶段 | 稳态速度 | 30 s 位移 | wrench 发布数 |
|---|---|---|---|
| 修正前 | 0.0490 m/s | 0.68 m | 1138 |
| 手工单条 wrench（定位用） | 0.5703 m/s | 16.54 m | 1 |
| 修正后（走 `/cmd_vel`） | 0.5640 m/s | 15.80 m | 1 |

修正后与理论值差约 1.3%。发布数从 1138 降到 1（clear 2 条），
说明门限确实只在指令真正变化时才触发。

停止回归检查：`/cmd_vel` 开 12 s 后停止，峰值 0.5733 m/s，
末段降到 0.0566 m/s，确认超时清除未被两周期拆分破坏。

水面航行期间 z 始终在 `[0.9809, 0.9966]`，
即 ROV 一直待在水面平衡位，不需要定深控制器。

## 验收标准

1. 两个包构建通过，`thruster_allocator` 和 `thrust_to_wrench` 均启动正常。
2. 单次 launch 只生成一个名为 `auv` 的模型；`ApplyLinkWrench` 成功加载。
3. 发布 `/cmd_vel` 后，至少一路 `/thruster_N/thrust` 出现非零 `Float64`，并且 8 路 ROS-to-Gazebo Double bridge 均已建立。
4. 持续推力期间，Gazebo persistent wrench 消息目标为 `auv` / `MODEL`，force 或 torque 至少一项非零。
5. 持续推力期间，`/world/auv_empty/pose/info` 中 `auv` 的位置或姿态发生变化。
6. 停止 `/cmd_vel` 后约 0.5 秒，`/world/auv_empty/wrench/clear` 收到目标模型的清除消息，模型不再继续受到该节点施加的推力。
7. 分别测试 surge、sway、heave 和角速度命令，确认轴向、力矩方向及推力限幅符合预期。

当前状态：标准构建和关键 topic/message smoke test 已通过；最终的单实例运动、停止清除以及 6 自由度方向验收尚未全部签核。

## 构建命令

```bash
cd /home/yihan/auv_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select auv_control auv_description
source install/setup.bash
```

## 启动与操作

终端 A 启动完整 Fortress 闭环：

```bash
cd /home/yihan/auv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch auv_description gazebo_auv_fortress.launch.py
```

无 GUI 启动：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  gz_args:="-s -r -v 4 /home/yihan/auv_ws/install/auv_description/share/auv_description/worlds/auv_empty.sdf"
```

终端 B 以较低幅度持续发布 surge 命令：

```bash
cd /home/yihan/auv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {z: 0.0}}'
```

要结束测试，先在终端 B 按 `Ctrl-C` 停止输入，等待至少 0.5 秒让转换节点清除 persistent wrench，再在终端 A 按 `Ctrl-C` 关闭整套 launch。不要只结束 launch 父进程后立刻重启；确认旧 Gazebo 和 ROS 节点均已退出，避免 Transport topic 或模型重名干扰。

## 验收检查命令

检查 ROS 推力消息：

```bash
ros2 topic list -t | grep -E '/thruster_[1-8]/thrust'
ros2 topic echo /thruster_1/thrust
```

在终端 B 持续发命令时，检查 Gazebo wrench 与模型 pose：

```bash
ign topic -i -t /world/auv_empty/wrench/persistent
ign topic -e -t /world/auv_empty/wrench/persistent -n 1
ign topic -e -t /world/auv_empty/pose/info -n 1
```

在停止终端 B 的推力输入前，先在终端 C 启动监听；该话题不保存历史消息，不能在停止后才开始监听：

```bash
ign topic -e -t /world/auv_empty/wrench/clear
```

保持监听运行，然后在终端 B 按 `Ctrl-C` 停止 `/cmd_vel`。持续推力期间也会收到周期性的 `clear`，停止输入约 0.5 秒后会再收到一次针对 `auv` / `MODEL` 的清除消息，之后不再持续收到该节点的消息。

`EntityWrench` 是节点直接发送的 Ignition Transport 消息，不会出现在 `ros2 topic list` 中。Float64 bridge 仅供观察推力数值，不是 `ApplyLinkWrench` 的输入端。

## 已知限制

- `auv_empty.sdf` 使用零重力，便于单独检查刚体受力；当前没有水体浮力、阻力、附加质量或真实推进器流体模型，因此不能作为水下动力学仿真验收。
- 当前 allocator 增益属于调试初值。实物或高保真仿真前需对单位、方向、正反推力上限和饱和误差重新标定。
- 还未包含定深 PID、里程计/传感器 bridge、完整 TF 和 Nav2 AUV 参数。
- 几何参数目前分别记录在 Xacro、allocator 和转换节点；后续宜改为单一配置来源。
