# HIL 未来规划：Jetson 在环（算力可行性验证）

编写日期：2026-11-28
状态：**规划，未开工**。不排进当前关键路径，GATE-1 关闭之后再考虑。
对应参考：`相关论文/参考文章3.pdf`（Wang 等，IEEE IoT Journal 2026，
*An Energy-Efficient Risk-Aware Motion Planning Method for Hybrid-propulsion AUVs
in Cluttered Environments*）第 V.E 节。

---

## 1 先说清这件事能证明什么、不能证明什么

参考文章3 的 HIL 平台，环里的"hardware"**只有一块 Jetson Orin NX 计算板**。
原文 V.E 节：

> "The host PC runs the Gazebo underwater simulator, including the environment,
> AUV dynamics, and **simulated sensing modules**. The Jetson Orin NX executes
> local mapping, hybrid-mode kinodynamic search, and trajectory optimization.
> The generated trajectory references are returned to Gazebo for closed-loop execution."

它的感知是**仿真声呐模型**（V.A 节：`sensing range 30 m`、`FOV 120°` 的 imaging-sonar
模型），动力学用 UUV Simulator，场景是 90 m × 90 m 的仿真近岸环境。
全文唯一提到实物水池的地方在结论里，是未来工作：
*"further validate the system through water-tank and field experiments."*

**所以这一层 HIL 的命题很窄：规划/控制算法在算力受限的嵌入式板子上能实时跑完。**
文章3 的证据就是三个数（Table VIII + V.E 末段）：

| 量 | 文章3 实测 | 对照 |
|---|---:|---|
| 平均重规划时间 | 0.117 s | 重规划周期 2.0 s |
| 最大重规划时间 | 0.178 s | 同上 |
| 闭环位置 RMSE | 0.14 m | — |
| 闭环最大位置误差 | 0.24 m | — |

它**不能**证明的事（写论文时不要越界）：

- 不能证明感知真实性 —— 感知仍是仿真模型。
- 不能证明动力学真实性 —— 动力学仍在 Gazebo 里。
- 不能证明水下环境适应性 —— 没下水。

**对我们当前的卡点没有帮助**：现在的阻塞是 T10d 的横滚失稳与 GATE-1 未关闭
（见 `docs/week9/t10d_maneuvering.md`），换一块计算板不解决其中任何一条。
这是把它排在 GATE-1 之后的唯一理由。

---

## 2 我们这边的衔接代价：架构上几乎为零

已经是 ROS 2 Humble + Gazebo Fortress，节点划分天然就是 HIL 想要的形状。
当前 `gazebo_auv_fortress.launch.py` 起的五个东西：

| 组件 | 文件 | HIL 后归属 |
|---|---|---|
| Gazebo server + world | `launch:ign gazebo` | **主机** |
| `parameter_bridge`（12 条 topic） | `config/gz_thruster_bridge.yaml` | **主机** |
| `depth_sensor_sim` | `scripts/depth_sensor_sim.py` | **主机**（属仿真传感） |
| `thruster_allocator` | `src/thruster_allocator.cpp` | 可两边，建议 **Jetson** |
| `depth_attitude_controller` | `src/depth_attitude_controller.cpp` | **Jetson** |
| 将来的 avoider / risk gate（T11–T15） | 未实现 | **Jetson** |

跨机只靠 ROS 2 DDS 自动发现，**不需要改任何节点代码**。
桥接的 12 条 topic（`/clock`、`/thruster_1..8/thrust`、`/odom`、`/imu/data`、`/scan`）
全部是标准 ROS 2 消息，跨机直接可用。

---

## 3 真正要解决的四个问题

架构不用改，但有四处是必须处理的，按风险从高到低排。前两条是**原理性的**，
不处理会直接测出错误结论；后两条是工程细节。

### 3.1 `use_sim_time` 与 `/clock` 跨网络（最高风险）

这是整件事唯一真正的技术难点，必须先想清楚再动手。

现状：控制器以 `use_sim_time: True` 启动（`launch:90`），
定时器用 `rclcpp::create_timer(this, get_clock(), ...)`（`depth_attitude_controller.cpp:122-123`），
也就是**控制周期由仿真时钟驱动**；超时保护用 `now() - last_odom_time_`（`:239-240`），
同样走仿真时钟。`/clock` 由 Gazebo 经桥接发布（`gz_thruster_bridge.yaml:1-5`）。

跨机之后 `/clock` 要过网络，于是出现两个互相冲突的选择：

**选项 A：Jetson 继续用 `use_sim_time: True`。**
控制器的 50 Hz 节拍跟着仿真时钟走，和现在的单机行为一致，所有既有判据的口径不变。
但这样一来**测不出算力瓶颈**——如果 Jetson 算得慢，仿真时间会跟着它一起慢下来
（Gazebo 等不到指令就空转），RTF 掉了但 `actual_dt` 看起来仍然正常，
于是"实时性通过"这个结论是假的。文章3 要的恰恰是这个结论。

**选项 B：Jetson 用 `use_sim_time: False`（墙钟），Gazebo 侧跑 RTF ≈ 1.0。**
这才是真正的 hardware-in-the-loop：墙钟不等人，算不完就丢拍，
指标会如实暴露算力不足。代价是必须先确认 Gazebo 侧 RTF 稳定贴 1.0，
否则仿真时间与墙钟脱钩，控制器会在错误的时间尺度上工作。

**建议选 B**，但要先做 T1 的 RTF 测量（任务单 `:266` 已经记了这一条，
至今未做）。RTF 若本来就不稳，选项 B 不成立，这一整层 HIL 也就无从谈起。
这是一个**前置依赖，不是可选项**。

另外：`measure_t10c.py` 的三个 recorder 都订 `/clock` 作为时间基准
（`:43`、`:129`、`:242`），`depth_sensor_sim.py` 则直接用 `/odom` 的 header stamp
（`:30`）。选 B 之后，测量脚本跑在哪一侧、用哪个时钟，要显式定下来，
否则 CSV 里的 `sim_t` 和控制器实际节拍对不上。

### 3.2 网络延迟会进入控制回路（原理性）

控制器是 50 Hz（`control_period_ = 1/50 = 0.02 s`，`depth_attitude_controller.cpp:80`）。
跨机后 `/odom` 进、`/thruster_*/thrust` 出，**一个往返的网络延迟直接叠加在控制回路里**。
千兆有线局域网单程通常 0.2–1 ms，相对 20 ms 周期是 1–5%，量级上可以接受；
但 **WiFi 不行**——抖动动辄几十 ms，会超过一个控制周期。

**所以：必须有线连接，这一条写进验收前提。**

还有一个容易漏的点：D 项的微分滤波 `d_filter_tau = 0.03 s`（`controller.yaml:4`）
与网络抖动是同一量级。T4 的结论本来就是"未测得真实闭环阶跃的相位差"
（任务单 `:484`），跨机之后抖动进微分项，T4 那条悬着的问题会变得更难判。
HIL 跑完要重测 T4，不能假设它不受影响。

### 3.3 QoS 与丢包

现有发布者用的都是默认 QoS、深度 10（如 `thruster_allocator.cpp:26`、
`applied_publisher_`、各 `create_subscription(..., 10)` / `50`）。
默认是 RELIABLE，跨机丢包会触发重传，在 50 Hz 控制流上**重传比丢弃更糟**
（迟到的指令等于错误的指令）。

控制指令流（`/thruster_*/thrust`、`/cmd_vel`）与量测流（`/odom`、`/imu/data`、`/scan`）
都应考虑改 BEST_EFFORT + 深度 1。这是**要改代码**的，是这一层唯一需要动源码的地方。
改之前要确认它不影响单机行为，否则会污染既有的 T10/T10c 判据。

### 3.4 环境配置

- `ROS_DOMAIN_ID` 两机一致（当前代码里**没有任何地方设置过**，全仓检索无命中，走默认 0）。
- `RMW_IMPLEMENTATION` 两机一致（同样没有显式设置）。
- 两机都要 `source /opt/ros/humble/setup.bash` + `colcon build`，Jetson 侧只需
  `auv_control`（不需要 `auv_description` 的 Gazebo 依赖，但 launch 文件在那个包里，
  实际可能要拆一个纯控制器 launch 出来）。
- 注意 CLI 前缀是 `ign` 不是 `gz`（任务单 `:35`），这一条只影响主机侧。

---

## 4 分步计划

**前置（必做，不属于本层）**：GATE-1 关闭 + T1 的 RTF 测量通过。

| 步 | 内容 | 产出 |
|---|---|---|
| 1 | 拆一个纯控制器 launch（不含 Gazebo/bridge），参数化 `use_sim_time` | `auv_control/launch/controller_only.launch.py` |
| 2 | 同一台机器上双进程跑通（Gazebo 一个 launch、控制器一个 launch），验证拆分无回归 | T10c 前四条 + GATE-1 四轴与单机一致 |
| 3 | 换成两台机器、有线连接，`use_sim_time: True`（选项 A），验证通信链路 | topic 频率、端到端延迟分布 |
| 4 | 切 `use_sim_time: False`（选项 B），测算力指标 | 控制周期抖动、丢拍率、RTF |
| 5 | 重测 T10c 四条 + GATE-1 + T4 微分滤波 | 对照单机的退化量 |

第 2 步是**最有价值也最省事的一步**：它在单机上就能暴露 3.1–3.3 的大部分问题，
不需要任何硬件。即使 Jetson 一直不到位，第 2 步也该做，
因为它把"控制器与仿真解耦"这件事本身验证了。

---

## 5 验收判据（草案，数值待定）

照文章3 的口径，报这几个量：

- 控制周期实测分布：`actual_dt` 的均值与 p99（控制器状态里已有 `actual_dt` 字段，
  见 `docs/week8/controller_state_layout.md`）。目标 `0.02 ± 0.002 s`，
  与任务单 `:266` 的 T1 判据同口径。
- 丢拍率：`actual_dt > 0.025 s` 的比例。
- 端到端延迟：`/odom` 发出到对应 `/thruster_*/thrust` 发出的时间差。
- Gazebo 侧 RTF 全程 ≥ 0.95。
- **回归**：T10c 前四条、GATE-1 四轴、T4 微分滤波，相对单机的退化量要显式报出，
  不是"通过/不通过"而是"退化了多少"。

`[TODO]`：丢拍率阈值、端到端延迟上限由人定。文章3 没给这两个量的门槛
（它报的是重规划时间对重规划周期的比值），我们的控制器是 50 Hz 硬实时，
口径不能照抄，要自己定并在论文里标注为本文设定。

---

## 6 论文怎么写

可以写的：

- "控制与规划节点部署于嵌入式计算平台（Jetson），仿真环境与动力学运行于主机，
  经 ROS 2 DDS 构成硬件在环平台"——这是事实。
- 报算力指标，说明算法在资源受限平台上可实时执行。

**不可以写的**（文章3 自己也没写）：

- 不能说验证了感知真实性（感知仍是仿真模型：`gpu_lidar` 近似声呐、
  `depth_sensor_sim` 带噪真值）。
- 不能说验证了动力学真实性。
- 不能说做了实物实验。按文章3 的措辞，实物水池属于 future work。

诚实的表述是："硬件在环实验验证了算法在嵌入式平台上的实时可执行性；
传感与动力学仍为仿真，实物水池验证列为后续工作。"

---

## 7 与另两层的关系（仅备忘，本规划不做）

讨论里还提到过两层，都不在本文件范围内：

- **传感器在环**（老师原话"只用传感器不用机器人"）：文章3 **没有做这件事**，
  无可参考实现。我们这边的硬障碍是三个传感器都没有 ROS 2 驱动；
  且 DVL 是多普勒测速，传感器不动则读数恒零，速度环闭不了——这是物理限制。
  扫描声呐静态采集可行。
- **离线推进功率/阻尼辨识**（文章3 的 II.B 节，`R²_U=0.955 / RMSE 14.58 W`、
  `R²_F=0.959 / RMSE 22.44 W`）：不需要整机下水，能把 `xUabsU=15.3` 这类
  标着"工程估算值"的参数（`auv.xacro:200-204` 注释原文）换成实测依据。
  这是三层里唯一能改善当前实际问题的，但本次只做第一层。
