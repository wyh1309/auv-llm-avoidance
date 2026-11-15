# Codex 任务单：PID 收尾与二维避障

对象：`git@github.com:wyh1309/graduation_project.git`（`main`，基线 `23581a2`）
环境：ROS 2 Humble + Gazebo Fortress（Linux，`source /opt/ros/humble/setup.bash`）
编写日期：2026-11-14

---

## 0 这份任务单怎么用

每个任务是一张卡：目的、改哪里、接口契约、验收命令、验收判据。**一次只做一个任务，一个任务一个 commit**。commit 信息用冒号分层，不用逗号分隔。

三类标记：

- `[TODO]` = 留给人填的参数或决策，Codex 不要自己猜数值，写进代码时保留 `// TODO(human):` 注释并给默认值占位。
- `[GATE]` = 阶段性门禁，未通过不得进入下一阶段。
- `[VERIFY]` = 人必须亲自执行、看现象的验收，Codex 不代替。

所有"判据"里的数值是**判定门槛**，不是实测结果。第一轮跑完按实际响应调整门槛，并在 commit 信息里说明调整理由。

---

## 1 前置条件与三个已确认的坑

### 1.1 环境

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select auv_control auv_description
```

**CLI 前缀是 `ign` 不是 `gz`**（本机是 Gazebo Fortress，命令行仍是 Ignition 命名）。实测 `gz` 不存在，执行会返回 `Command 'gz' not found, but can be installed with: sudo apt install gazebo`——**不要照这句去 apt install**，那会装一个与 Fortress 冲突的版本，把现有插件和 world 全弄坏。查看 Gazebo 侧 topic 用 `ign topic -l` / `ign topic -e`。本文档后面凡写 `gz` 的地方一律按 `ign` 执行。

### 1.2 坑一：默认世界没有重力也没有浮力

`gazebo_auv_fortress.launch.py` 的 `world_name` 默认值是 `auv_empty`，而 `worlds/auv_empty.sdf` 写着 `<gravity>0 0 0</gravity>` 且没有 Buoyancy 插件。

**后果**：用默认参数启动时，`net_buoyancy` 前馈和深度 PID 全部作用在一个零重力、无浮力的世界里，测出来的"深度闭环"没有物理意义。

**规矩**：所有控制相关测试必须显式写 `world_name:=auv_underwater`。这条写进本任务单每一个验收命令。

### 1.3 坑二（已修正）：`/clock` 是通的，问题在 `dt` 用固定值

这里原有一处判断错误，记下来避免重复：`gz_thruster_bridge.yaml` 里没有 `/clock` 条目，我据此推断"clock 没桥接、超时保护是坏的"。**实测 `/clock` 在 ROS 图里本来就存在**——launch include 的 `ros_gz_sim/gz_sim.launch.py` 自带 clock 桥接。所以超时判断不是恒假的，不要再往 yaml 里加时钟桥接。

真正的问题在控制步长：

```cpp
const double dt = control_period_;   // 永远是 0.02
```

定时器是 `create_wall_timer`，按**墙钟** 50 Hz 触发；而 `use_sim_time: true` 时 `now()` 读的是**仿真时间**。当 real-time factor 降到 1 以下（复杂场景必然如此），每 20 ms 墙钟时间里仿真只推进了更短的一段，控制器却仍按 0.02 积分——等效积分增益随 RTF 漂移。同一组增益在不同场景表现不同，实验不可复现。T1 修这个。

### 1.4 坑三：模型里没有任何传感器

`auv.xacro` 只有 8 推进器、浮力、水动力和 OdometryPublisher。**没有 IMU、没有深度计、没有测距**。控制器现在吃的是 `/odom` 真值，论文 Section III.C 却写着"IMU σ≈0.01、压力深度计、前视声呐"。阶段 C 补上，论文那句话才立得住。

### 1.5 不可违背的三条

1. 不改 `auv.xacro` 里的物理参数（质量、惯性、浮力体积、推力上限），除非任务明确要求。
2. 不引入新依赖包（除 `ros_gz_interfaces`、`tf2`、`tf2_geometry_msgs` 这类同源包）。
3. 不在控制器里写死任何增益，一律走 `controller.yaml`。

---

## 2 任务依赖图

```text
阶段A  T0 观测基线 ── T1 控制步长 ── T2 frame 判定
                                          │
阶段B                    T3 分配器 ── T4 微分滤波 ── T5 诊断topic
                                          │
阶段C                    T6 IMU ── T7 深度计 ── T8 水平测距
                                          │
阶段D                       T9 阶跃记录 ── T10 按轴整定  [GATE-1]
                                                        │
阶段E   T10b 最小场景 ── T11 避障骨架 ── T12 APF ── T13 改进APF ── T14 VO ── T15 风险门控
                                                        │
阶段F           T16 四场景扩展 ── T17 十指标 ── T18 B1-B5 跑批  [GATE-2]
                                                        │
阶段G（可选）              T19 LLM bridge
```

`[GATE-1]`：姿态三轴与深度都通过整定判据，才允许进避障。避障层依赖控制环稳定，否则测出来的是控制问题不是避障问题。
`[GATE-2]`：B1-B5 跑出完整 CSV 且无 NaN、无中断，才允许把数字写进论文。

### 2.1 实际执行顺序（2026-11-15 二次调整，优先遵守）

编号只为互相引用，执行顺序按这里：

```text
T0（按新判据直接 commit） → T9v1 → T6 IMU → T2 → T1 → T3 → T5 → T9v2 → T4 → T10
```

四处调整的理由：

1. **T0 不悬置，现在就验收并 commit**。T0 的判据已改成定性（符号翻转 + 角速度收敛），Codex 那一次的观测已经满足这两条。它的交付物是脚本加"yaw 符号链正常"这个结论，不需要 CSV。定量复核（`+0.3` 与 `−0.3` 是否真不对称）另算，不阻塞 T0。
2. **T9 拆成 v1/v2，v1 不依赖 T5**。原写法让 T9 订阅 `/controller_state`，可那个 topic 由 T5 创建、T5 在阶段 B——按原样提前，T9 会卡在没有 topic 上。v1 只订 `/odom`（时间、姿态、角速度、深度），够 T0 复核和 T2 判定用；v2 等 T5 完成后再加诊断列。
3. **T6（IMU）提到 T2 之前**。T2 要把 `/odom` 的角速度定性到某个坐标系，最干净的判据是拿 IMU 的机体系角速度做真值对比；靠"让姿态接近水平"做近似已被 T0 证伪（俯仰在 8~15° 振荡）。
4. **T1 挪到 T2 之后**。T1 改 dt 会让控制律随之变化，先定死观测量（T2）再改步长，免得两件事混在一起分不清是哪边。

### 2.2 从实测得到的三条物理事实（2026-11-15）

**一、开环状态下 AUV 必然上浮。** T9v1 在 `spawn_z=-4.0`、`enable_controller:=false` 下记到稳态 `vz ≈ 0.29 m/s`——12.5 s 内 `z` 从 −2.755 升到 +0.912，折 0.293 m/s，与 `2.3544 = 30.4 v²` 解出的 0.278 对得上。净正浮力 2.3544 N 没有人去配平，控制器关着就没有深度前馈那一项。

推论：**任何超过 10 s 的开环实验都会浮到接近水面**。定深类实验（T10 的深度整定、T11 起的避障）必须把深度环打开，不能靠"水够深"来兜。

**上浮叠上倾角，还会带出水平漂移。** T9v1 的数据里 `x` 从 0.02360 走到 0.02541（0.06 s，`dx/dt ≈ 0.030 m/s`），同一段 `vx` 报 0.065，两者不等。按 pitch = −8° 做旋转，`0.99 × 0.065 + 0.138 × 0.266 ≈ 0.028`，与 `dx/dt` 吻合——这说明 `/odom` 的 `twist` 是**机体系**速度、`pose` 是世界系。

机理：机体倾 −8°，世界 z 方向的净浮力 2.3544 N 在机体系分解出 `2.3544 × sin8° ≈ 0.33 N` 的 x 分量，这个分量把机体往前推。所以开环时看到的"平移"不是推力分配错了，是**一边上浮一边前进**，姿态几乎不变，视觉上就像平动。

推论：**开环状态下不存在定点悬停**。做避障实验时，"静止起步"这个前提要由深度环和姿态环来保证，不能默认成立。

**二、`pitch` 停在 −8.1° 是一个静态平衡角，既不是振荡也不是漂移（2026-11-15 二次更正）。**

15 s 的完整序列把这件事定死了：t = 0.46 到 12.96 这一段，`r_y` 始终在 ±0.005 内（多数帧只有 ±0.0002），`pitch` 恒定在 −0.1415 rad。**角速度为零、姿态不动**，机体稳定地停在 −8.1° 这个角上。

前两版的判断都作废：

- 初版写"yaw 激发俯仰振荡、欠阻尼压不住"，错。
- 第二版写"以 −1.18°/s 匀速下沉"，也错——那是拿相隔 0.02 s 的两帧外推趋势，两帧里数值不变是必然的。

真实情况是静态平衡：倾斜产生的浮力恢复力矩（约 +0.0065 N·m，方向把 pitch 往 0 拉）与另一个恒定力矩抵消，机体停在非零角上。另一个力矩的来源还没定，候选是上浮时水动力作用点与质心不重合，或浮力/惯性几何有偏移。

这个静止角不影响 T0 判据，但 **T2 仍然要做**——它要回答的是 `/odom` 的 twist 在哪个坐标系，不是解释这 8°。

**三、15 s 的开环测试会出水，出水段的数据全部作废。**

同一段序列里 `z` 从 −2.755 升到 +0.912（t=12.96），`t=13.46` 到 **1.041**。水面在 z=1.2，机体半高约 0.21，所以 13.4 前后已经开始部分出水。

之后的四行：`z` 从 1.041 掉到 0.969、0.886、0.857（**开始下沉**），`pitch` 从 −0.05 甩到 +0.227 再回落，`r_y` 打到 +0.682 / −0.350。浮力被空气密度削掉，机体掉回来，姿态跟着乱摆。

`|r_y| > 0.1` 的点共 84 个，占 751 行的 11.19%，**全部落在 t > 13.3 这一段**。前 13 秒是干净的，后 1.7 秒是废数据。

硬约束：**开环单次不超过 10 s**。10 s 上浮约 2.9 m，从 −4 到 −1.1，仍在水下且留 2.3 m 余量。不要为了凑行数把时长拉长。

这个倾角本身不违反 T0 判据（那条只看符号翻转和收敛），但有两处后果：

- 前视声呐若按机体系水平安装，实际扫描平面会斜约 8°；
- 论文里"定深平面内水平避障"要写清是机体系水平面还是世界水平面。

先按现有姿态往下做，不必现在纠——T10 姿态环上线后，压平这个倾角只需要约 0.0065 N·m 的持续力矩，pitch 通道 kp=1.0 时对应误差 0.37°，完全压得住。但**T11 之前必须确认这个倾角的来源**（spawn 初始姿态、还是惯性原点偏移），否则没法解释论文里"定深"到底定在哪。

---

## 3 阶段 A：把观测做干净

### T0 建立定深单轴标定基线

**目的**：在干净条件下拿到 yaw 开环响应的可信数据，替代之前近水面、姿态在晃的那组观测。

**改动**：新增 `auv_control/scripts/baseline_sweep.sh`（或 `.py`），只做流程编排，不写控制逻辑。

**验收**（人执行）：

```bash
# 终端 1：起世界，不启控制器
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-3.0 enable_controller:=false

# 终端 2：开环阶跃，逐档给力矩，每档 5 s 后自动停
timeout 5 ros2 topic pub --rate 10 /cmd_wrench geometry_msgs/msg/Wrench \
  "{torque: {z: 0.3}}"
timeout 5 ros2 topic pub --rate 10 /cmd_wrench geometry_msgs/msg/Wrench \
  "{torque: {z: -0.3}}"

# 终端 3：记录。现阶段只用来看符号方向，别用它算峰值
ros2 topic echo /odom --field twist.twist.angular.z
ros2 topic echo /odom --field pose.pose.orientation
```

定量数据要等 T9 的记录器出 CSV 再补。上面这条只是肉眼确认方向对不对。

**判据（2026-11-15 修正）**：

必须通过（这两条够了就能 commit）：

- 指令符号翻转时 `twist.angular.z` 符号跟着翻，且无延迟反转。
- 每档 5 s 内角速度单调趋近一个有限值，不持续发散、不出现符号自翻转。

记录但不作为通过条件：

- roll/pitch 的峰值与振荡周期。
- 原判据里那条"roll/pitch 全程 < 2°"**作废**。开环给 yaw 力矩，俯仰必然被激发：水平推进器轴心在 z=0.01 m 处偏心，会产生 `τ_y`；而被动恢复刚度只有 2.33 N·m/rad，衰减很慢。实测落在 8~15° 是正常物理现象，**不是模型错误，也不是因为接近水面**——把它当失败条件会让这张卡永远过不了。
- 这两个数只作记录，留给 T2 解释角速度与 yaw 变化率的偏差，留给 T10 看姿态环的初值。

**关于 2026-11-15 那一次的结论**：

- 符号翻转已观察到，满足第一条。
- 角速度在 5 s 内是否"趋近有限值"没有连续数据支撑，但 `min=-0.3339 / max=0.0671` 没有发散迹象，按第二条放行。
- **因此 T0 可以 commit**，交付物是 `baseline_sweep.sh` 加"yaw 符号链正常"这个结论，不需要等 CSV。
- `+0.3` 档峰值 0.067、`−0.3` 档 −0.334 看着像五倍不对称，但这个数不能信：采样零散、时间轴没对齐、两档不是同一段连续记录。**这一项单独挂账**，等 T9v1 出 CSV 后重跑一次再判，**不写进 T0 的验收条件**，也不许现在拿它改增益。

**不做**：这一轮不改任何增益。

---

### T1 控制步长改用真实仿真时间

**目的**：让 PID 的 `dt` 与实际仿真推进同步，避免 real-time factor 变化时等效增益漂移、实验不可复现。

**前提（重要，别搞反）**：`/clock` **本来就存在**。`gz_thruster_bridge.yaml` 里虽然没有 `/clock` 条目，但 launch 通过 `IncludeLaunchDescription` 调用的 `ros_gz_sim/gz_sim.launch.py` 自带 clock 桥接，`ros2 topic list` 能直接看到 `/clock`。**不要再往 yaml 里加一条 clock 桥接**，那会变成两个 publisher。

需要区分的一种情况：`ros2 topic list` 里有 `/clock` 不等于有数据。bridge 进程只要活着就会注册 publisher，但仿真没跑时不会有消息。判断有没有数据流用：

```bash
ros2 topic info /clock          # 看 publisher 数量
ros2 topic hz /clock            # 至少等 2~3 秒再判断，不要按一下就 Ctrl-C
```

**改动**：

1. `on_odom` 里改记 `msg->header.stamp`，并在下一次回调算 `dt = stamp − last_stamp`。
2. `dt` 钳位到 `[0.5 × control_period_, 3 × control_period_]`，防止断流恢复时出现过大步长。
3. 定时器从 `create_wall_timer` 换成 `create_timer`（跟随 ROS 时钟，`use_sim_time=true` 时即仿真时钟）。
4. 超时判断继续用 `now()` 与 `last_odom_time_` 比较，但 `last_odom_time_` 取 odom 的 header 时间戳而不是 `now()`。
5. 把实际 `dt` 输出到诊断 topic（字段见 T5 的 `actual_dt`）。

`[TODO]`：`odom_timeout` 取 0.5 s 是否合适，人定。

**验收**：

```bash
# 终端 1
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-3.0 enable_controller:=true headless:=true

# 终端 2：等仿真起来再测
ros2 topic hz /clock                      # 先确认有数据流，不是只有注册
ros2 topic echo /controller_state --once  # 看 actual_dt
```

**判据**：正常场景 `actual_dt` 稳定在 `0.02 ± 0.002`；把场景弄复杂（或临时调小 `max_step_size` 让 RTF 降到 0.5 左右），`actual_dt` 随之变大但控制律不发散。

**不做**：不改任何增益；不重复加 clock 桥接；不动 URDF 物理参数。

---

### T2 判定 `/odom` 的 twist 到底是哪个坐标系

**目的**：把"力矩与角速度方向不一致"定性。**这一步只做测量和判定，不改控制律，也不改增益。**

**前置**：T6（IMU）必须先做完。没有 IMU 就没有机体系角速度的真值，只能靠"把姿态压平"做近似——T0 已经证明开环 yaw 下俯仰在 8~15° 振荡，压不平。

**方法**（不依赖姿态水平，任何姿态都成立）：

IMU 的 `angular_velocity` 是严格机体系量，拿它当参照，取同一时刻两边做差：

- 三轴都吻合（差 < 0.02 rad/s）→ `/odom` 也是机体系，T4 不用加旋转。
- `/odom` 与 IMU 差一个随姿态变化的旋转量（即 `ω_odom = R(φ,θ,ψ) · ω_imu`）→ `/odom` 是世界系，T4 必须加反旋转。

**改动**：新增 `auv_control/src/odom_probe.py`，同时订阅 `/imu/data` 的 `angular_velocity` 与 `/odom` 的 `twist.angular`，按时间戳对齐写 CSV，列固定：

```text
t, yaw, pitch, roll,
r_odom_x, r_odom_y, r_odom_z,
r_imu_x, r_imu_y, r_imu_z,
diff_x, diff_y, diff_z
```

`[VERIFY]`：人执行（结论由人拍）。

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-4.0 enable_controller:=false
# 给一段 yaw 力矩把姿态搅起来，让俯仰明显非零，同时记录
timeout 8 ros2 topic pub --rate 10 /cmd_wrench geometry_msgs/msg/Wrench \
  "{torque: {z: 0.3}}"
ros2 run auv_control odom_probe --ros-args -p duration:=15.0 -p out:=/tmp/probe.csv
```

**判据**：

| 观测 | 结论 | 下一步 |
|---|---|---|
| 三轴 `diff` 全程 < 0.02 rad/s | `/odom` 是机体系 | T4 只做滤波，不加旋转 |
| `diff` 随 pitch 非零而变大，且符合 `R(φ,θ,ψ)` 关系 | `/odom` 是世界系 | T4 用四元数把 ω 转到机体系 |
| `diff` 与姿态对不上，或量级远超合理范围 | 都不是，查 `/odom` 实际来源插件 | 停下先给结论，别改代码 |

**产出**：`docs/week8/odom_frame_finding.md`，写结论 + CSV 路径 + 支撑结论的那几行数据。**这个结论决定 T4 是否要加坐标变换，必须由人看完 CSV 拍板，Codex 不许自己填。**

---

### T2b 执行顺序说明：IMU 卡片提前

T6 是 IMU，编号在阶段 C，但按 2.1 节的顺序，**它必须排在 T2 之前**。具体改法见 T6 那一节，这里只记顺序，不重复内容。

---

## 4 阶段 B：控制通道

### T3 分配器饱和时保住深度与姿态通道

**目的**：现在 `thruster_allocator` 的饱和处理是全局等比缩放：

```cpp
scale = std::min(scale, limit / std::abs(thrusts[i]));
thrusts *= scale;
```

任一推进器撞限幅，**全部 8 个推力（包括配平浮力的 `force.z`）一起缩小**。yaw 一大机动就把深度带跑，这解释了"力矩掉了但角速度还在"。

**改动**：

1. 改为优先级加权：`force.z` 与三轴力矩为高优先级，`force.x/y` 为低优先级。饱和时先牺牲低优先级分量。
2. 新增发布 `/cmd_wrench_applied`（实际施加的六维 wrench）与 `/thrust_saturation` 保持不变。

`[TODO]`：优先级权重（建议 x/y 权重 0.5，z 与力矩 1.0）由人定，写进参数而不是硬编码。

**验收**：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-3.0 enable_controller:=false
ros2 topic pub --rate 10 /cmd_wrench geometry_msgs/msg/Wrench \
  "{force: {z: 2.3544}, torque: {z: 5.0}}"
ros2 topic echo /cmd_wrench_applied
ros2 topic echo /thrust_saturation
```

**判据**：

- `scale` 降到 1 以下时，`/cmd_wrench_applied` 的 `force.z` 仍在请求值的 95% 以上。
- `force.z` 偏差 > 5% 而 torque 明显下降，说明优先级生效。
- 空载（只给 `force.z`，无力矩）时 `scale` 回到 1.0。

---

### T4 D 项滤波，并按 T2 结论决定是否加坐标变换

**目的**：`Pid::update` 里 D 项直接用 `twist.angular` 原始值，50 Hz 微分会把噪声整个打进力矩；若 T2 判定为世界系，还要先把角速度转到机体系。

**改动**：

1. `pid.hpp` 增加一阶低通：`rate_f = α·rate + (1−α)·rate_f`，`α` 由 `d_filter_tau` 决定。
2. 若 T2 结论为世界系：在 `on_odom` 里用四元数把 `twist.angular` 旋转到机体系再存。
3. 三个姿态律的 D 项都走滤波后的量。

`[TODO]`：`d_filter_tau` 取 0.02~0.05 s，由人定；`α = dt/(tau+dt)`。

**验收**：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-3.0 enable_controller:=true
ros2 topic echo /controller_state   # 看 raw rate 与 filtered rate
```

**判据**：静止悬停时，滤波后角速度的标准差 ≤ 原始值的 1/3；阶跃时滤波后信号相位滞后不超过 0.1 s。

---

### T5 控制器诊断话题

**目的**：现在控制器只有一个输出，跑实验时看不到内部量，没法判"是控制器在追还是分配器在削"。

**改动**：新增 `/controller_state`（自定义消息或 `std_msgs/Float64MultiArray`，字段顺序写进注释）：

```text
[0]  desired_yaw          [1]  yaw_est           [2]  yaw_error
[3]  r_raw               [4]  r_filtered        [5]  tau_z_cmd
[6]  tau_z_applied       [7]  force_z_cmd       [8]  force_z_applied
[9]  saturation_scale    [10] mode        (0=cruise, 1=avoidance)
[11] z_est               [12] cloud_admit (0/1)      [13] actual_dt
```

每个索引与一个量一一对应，T9 的 CSV 直接按这个顺序取列。

`[TODO]`：字段顺序定下来后写进 `docs/week8/controller_state_layout.md`，后续所有脚本按这个读。

**验收**：

```bash
ros2 topic hz /controller_state     # 期望 ≈ 50 Hz
ros2 topic echo /controller_state --once
```

**判据**：频率与 `control_rate` 一致；`yaw_error` 与 `desired_yaw − yaw_est` 数值一致；`saturation_scale` 与 `/thrust_saturation` 同值。

---

## 5 阶段 C：补感知

### T6 加 IMU

**执行顺序**：按 2.1 节，本卡**提前**到 T0 之后、T2 之前做。没有它 T2 判不了。

**目的**：提供机体系角速度与姿态，作为 EKF 输入，也是论文 Section III.C 那句话的依据。

**改动**：

1. `auv.xacro` 在 `base_link` 下加 `type="imu"` 传感器，`update_rate` 100，`<topic>imu/data</topic>`。
2. 噪声参数做成 xacro property，默认 `σ_gyro = σ_accel = 0.01`。
3. `gz_thruster_bridge.yaml` 加 `ignition.msgs.IMU ↔ sensor_msgs/msg/Imu`，`GZ_TO_ROS`。

`[TODO]`：噪声 sigma 的最终值按论文写的 0.01 保持，跑出来若影响整定再调，调了同步改论文。

**验收**：

```bash
ros2 topic hz /imu/data                          # 期望 ≈ 100 Hz
ros2 topic echo /imu/data --once --field angular_velocity
ros2 topic echo /imu/data --once --field orientation
```

**判据**：

- 频率 ≥ 95 Hz。
- 静置时三轴角速度绝对值 < 0.05 rad/s（噪声量级）。
- IMU 的姿态与 `/odom` 的 orientation 夹角 < 5°。
- **关键**：`/imu/data` 的 `angular_velocity` 与 `/odom` 的 `twist.angular` 在同一时刻对比，差异就是 T2 那个 frame 问题的独立证据。把这条对比结果补进 `odom_frame_finding.md`。

---

### T7 加深度计

**目的**：控制器不再依赖 `/odom` 的真值 z。论文写着有压力深度计，代码里必须有。

**改动**：

1. `auv.xacro` 加一个 `type="depth"` 或 `type="air_pressure"` 传感器（Fortress 可用 `air_pressure` 折算深度），输出 `/depth_sensor`。
2. 桥接到 `sensor_msgs/msg/FluidPressure` 或 `std_msgs/msg/Float64`。
3. 控制器增加 `depth_source` 参数：`odom` / `sensor`，默认 `sensor`。

`[TODO]`：折算公式 `z = p/(ρg)`（含大气压偏置）由人确认符号与基准面。

**验收**：

```bash
ros2 topic echo /depth_sensor --once
# 三个站位分别读数
ros2 launch ... spawn_z:=-2.0    # 读一次
ros2 launch ... spawn_z:=-3.0    # 读一次
ros2 launch ... spawn_z:=-4.0    # 读一次
```

**判据**：三档读数随设定深度单调变化，且与 `spawn_z` 的偏差 < 0.05 m；静止时读数抖动标准差 < 0.01 m。

---

### T8 加水平面 360° 测距

**目的**：二维避障的唯一感知输入。必须是**水平面单层**扫描，不要 3D 点云。

**改动**：

1. `auv.xacro` 加 `type="gpu_lidar"`，`<horizontal><samples>360</samples><min_angle>-π</min_angle><max_angle>π</max_angle></horizontal>`，垂直方向只留 1 线（`<vertical><samples>1</samples>`），量程 `min 0.2 / max 10.0`，`update_rate` 10。
2. 桥接 `ignition.msgs.LaserScan ↔ sensor_msgs/msg/LaserScan`。
3. 传感器装在 `base_link` 的 x 前向、z 略高于中心处，位置写进注释。

`[TODO]`：量程与安装位置由人定；论文里若写"前视声呐"，此处要在论文注明"用单层激光测距近似声呐"。

**验收**：

```bash
ros2 topic hz /scan                  # 期望 ≈ 10 Hz
ros2 topic echo /scan --once --field ranges
```

**判据**：

- 空世界（只放水面）时，全周 `ranges` 中位数 > 5 m 或为 `inf`。
- 在 AUV 正前方 1.0 m 放一个 0.3 m 直径圆柱，对应角度的 `ranges` 读数 = 1.0 ± 0.05 m。
- `ranges` 长度 = 360。

---

## 6 阶段 D：整定

### T9 阶跃测试记录器

**执行顺序**：按 2.1 节，本卡分两步，都提前。**v1 不依赖 T5**，因为 `/controller_state` 那时还不存在。

- **T9v1**：只订 `/odom`，排在 T0 之后、T6 之前。
- **T9v2**：加诊断字段，排在 T5 之后。

**目的**：整定质量取决于数据质量。T0 复核和 T2 定性只需要 `/odom` 里的时间、姿态、角速度、深度，不必等诊断 topic。

**改动 v1**：新增 `auv_control/scripts/step_logger.py`，只订阅 `/odom`，收到一帧写一行，列固定为下面 9 列。**`yaw`/`pitch`/`roll` 必须由四元数解算后写入，不要直接把 `/odom` 的 16 个原始字段倒出来。**

```text
t, yaw, pitch, roll, r_x, r_y, r_z, z, v_z
```

`t` 取 `header.stamp` 换算成相对秒（首帧归零），不取墙钟。参数 `--duration`（秒）与 `--out`（路径）。

**两条实现硬要求**（第一次实现踩过）：

- `--duration 15` 必须真记满 15 s。第一次只写了 214 行、`t` 到 4.28 s 就停了，说明参数没被读到或者进程提前退出。**行数对不上先去查参数解析，不许回头改判据。**
- 列数必须是 9。想保留原始数据就另存一份 `<out>.raw.csv`，判据只认 9 列那份。

**改动 v2**（T5 完成后）：增加 `/controller_state` 订阅，列扩展为：

```text
t, yaw_target, yaw_est, r_raw, r_filtered, tau_z_cmd, tau_z_applied,
force_z_cmd, force_z_applied, z_est, saturation_scale, mode, actual_dt
```

并加 `--axis yaw|pitch|roll|depth --amp`，在 t=2 s 自动打阶跃。

`[TODO]`：无。

**验收 v1**：

```bash
ros2 run auv_control step_logger --duration 15 --out /tmp/t0_z4.csv
head -3 /tmp/t0_z4.csv
wc -l /tmp/t0_z4.csv
```

**判据 v1**：行数 ≈ `duration × 50`（`/odom` 是 50 Hz，15 s 约 750 行）±5%；无 NaN；`t` 单调递增且增量稳定在 0.02 附近；`yaw` 与 `r_z` 同段数据可以直接算 `d(yaw)/dt` 并与 `r_z` 对比。

**验收 v2**：`ros2 run auv_control step_logger --axis yaw --amp 0.3 --out /tmp/yaw_step.csv`

**判据 v2**：`yaw_target` 阶跃前后差值为 `amp`；`actual_dt ≈ 0.02`；`tau_z_applied` 与 `/cmd_wrench_applied` 同值。

---

### T10 按轴整定，顺序固定 depth → roll/pitch → yaw

**目的**：把四个通道从"模型算的临时值"变成"有响应数据支撑的值"。

**改动**：只改 `controller.yaml`，每次一个轴，记录改动前后对比。

`[TODO]`：新增益由人根据 T9 的 CSV 定，Codex 不自己选。

**判据**（判定门槛，第一轮按此判，之后按实际调整并写进 commit）：

| 通道 | 稳态误差 | 超调 | 调节时间 |
|---|---|---|---|
| depth | < 0.05 m | < 10% | < 8 s |
| roll | < 1° | < 15% | < 6 s |
| pitch | < 1° | < 15% | < 6 s |
| yaw | < 2° | < 20% | < 8 s |

**额外判据**：`saturation_scale` 在全程 ≥ 0.9（若长期饱和，说明增益或限幅不合理，回去改 T10 而不是硬凑指标）。

**产出**：`docs/week8/pid_tuning_table.md`，四个通道各一张表：初值、终值、稳态误差、超调、调节时间、对应 CSV 路径。

`[GATE-1]`：四行全部达标才进阶段 E。

---

## 7 阶段 E：二维避障

**统一接口契约**（T11 定死，后面四个策略都遵守）：

- 节点名 `auv_local_avoider`，运行频率 10 Hz，部署在 `auv_control` 包。
- 订阅：`/odom`（pose+twist）、`/scan`（LaserScan）、`/goal_cmd_vel`（`geometry_msgs/Twist`，来自外层目标）。
- 发布：`/cmd_vel`（`geometry_msgs/Twist`，改写后的机体系速度指令）、`/avoidance_state`。
- `/avoidance_state` 字段固定：

```text
[0] mode (0=cruise, 1=avoidance)
[1] R(t)
[2] d_min
[3] policy_id (1..5 对应 B1..B5)
[4] N_switch 累计换模式次数
```

- **所有策略只输出机体系速度修正，不直接写力矩**。力矩由控制器负责。
- **只做水平面**：所有距离和视线向量取 x-y 投影，忽略 z。

### T10b 最小可用场景（阶段 E 的入口，必须先做）

**目的**：T12/T13/T14 的验收都需要"单障碍"和"窄通道"两个场景。原先把场景放在 T16，会造成依赖倒置——策略还没法验，场景还没造。所以先做最小场景，四场景矩阵留到 T16 扩展。

**改动**：新增 `worlds/auv_scene_obstacle.sdf`（单静态圆柱，直径 0.3 m，位于 AUV 前向 1.5 m）与 `worlds/auv_scene_channel.sdf`（两侧平行墙，通道宽 1.2 m，长 6 m）。障碍是 `static` model，坐标写死在 SDF 注释里。

`[TODO]`：障碍直径、通道宽度、初始位置由人定，定完写进 `docs/week8/scenario_table.md` 的初版。

**验收**：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_scene_obstacle spawn_z:=-3.0 enable_controller:=false
ros2 topic echo /scan --once --field ranges
```

**判据**：

- 两个场景都能起，无报错。
- 单障碍场景：正前方 1.5 m 处对应角度扇区的 `ranges` 读数 = 1.5 ± 0.1 m。
- 窄通道场景：两侧对应角度的最小值 ≈ 0.6 m（通道半宽）。
- 场景 SDF 里的坐标与 `scenario_table.md` 初版一致。

### T11 避障节点骨架 + 策略接口

**目的**：先把接口和一成不变的骨架落地，策略留空。

**改动**：

1. 新增 `auv_local_avoider.cpp` + `avoidance_policy.hpp`（纯虚接口）：

```cpp
class AvoidancePolicy {
public:
  virtual ~AvoidancePolicy() = default;
  // 返回机体系速度修正 (vx, vy, wz)，单位 m/s, rad/s，必须在 bound 内
  virtual std::array<double, 3> compute(
    const Pose2D & pose, const std::vector<double> & scan, double dt) = 0;
};
```

2. 策略用 pluginlib 或工厂注册，`policy_id` 由参数选（1..5）。
3. 骨架负责：scan 极坐标转最近点、`d_min` 计算、安全钳位、发布。
4. 五个策略类先全部返回零，只有骨架能跑。

`[TODO]`：`v_max`、`w_max`、`d_safe` 三个量和各自的默认值由人定。

**验收**：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-3.0 enable_controller:=true
ros2 run auv_control auv_local_avoider --ros-args -p policy_id:=1
ros2 topic hz /avoidance_state        # 期望 ≈ 10 Hz
ros2 topic echo /avoidance_state --once
```

**判据**：`/avoidance_state` 10 Hz ± 1；`d_min` 在空世界时为量程上限；`mode` 恒为 0；`/cmd_vel` 等于 `/goal_cmd_vel`（策略全零，不干预）。

---

### T12 朴素 APF（B1 基线）

**目的**：多方法对比的对照组，必须"朴素"——单一固定阈值、无任何修正项。

**改动**：实现 `NaiveApf`：引力朝目标，斥力 `k_r(1/d − 1/d0)`，`d < d0` 时生效，无 GNRON、无接近速度、无模式切换。

`[TODO]`：`k_r`、`d0`、`k_a` 由人定。

**验收**（场景用 T10b 的 `auv_scene_obstacle`）：单障碍正前方 1.5 m，目标在障碍后方 3 m。

**判据**：能绕过障碍并到达目标 1 m 内；在窄通道场景下允许失败（B1 就是会被困的那个），但要记录失败形态（停滞点坐标、`d_min`）。

---

### T13 改进 APF（B3：GNRON + 接近速度）

**目的**：修掉朴素 APF 的两个经典失效——目标附近被困、动态障碍来不及。

**改动**：在 `NaiveApf` 基础上只加两项：

1. GNRON：目标附近斥力按 `distance_to_goal` 缩放，避免目标在障碍阴影里时被斥力推开。
2. 沿视线的接近速度项：`v_r·u_los` 计入斥力，迎面来的障碍提前加大斥力。

`[TODO]`：两项的增益与缩放指数由人定。

**验收**：同 T12 场景（T10b 的 `auv_scene_obstacle`），另加 T10b 的 `auv_scene_channel`。

**判据**：B3 与 B1 在同一场景下对比，B3 的 `d_min` 不减（不更危险）且成功率不低于 B1；在窄通道场景 B3 必须能通过而 B1 不能（这是 B3 存在的理由，若做不到说明实现不对）。

---

### T14 VO（B4：速度障碍）

**目的**：处理移动障碍。APF 只看距离，看不到相对速度。

**改动**：实现 `VelocityObstacle`：由 `d_min` 对应的障碍点与相对速度，构造速度障碍锥，选锥外最近可行速度。

`[TODO]`：时间视界 `tau` 由人定。

**验收**（分两步，第二步必须等 T16 做完才执行）：

1. 静态（T10b 的 `auv_scene_obstacle`）：B4 不比 B3 差，`d_min` 不减，碰撞率为 0。
2. 动态（T16 的 `auv_scene_moving`，横向穿越、速度 0.9 m/s、AUV 0.56 m/s）：B4 的 `d_min` 明确大于 B3 且碰撞率为 0。**这一步提前做会测不出差异，因为那时还没有移动障碍场景。**

**判据**：B4 与 B3 对比，B4 的 `d_min` 更大（更安全）且碰撞率为 0；在静态窄通道场景 B4 不劣于 B3（VO 不该破坏静态表现）。

---

### T15 风险门控（B5）

**目的**：论文的核心方法。用单一风险评分 R(t) 同时门控三件事。

**改动**：

1. 实现 R(t)，三项与论文 Eq.(3) 一致：

```text
R = w_d · [1 − d_min/d_safe]+
  + w_v · [v_r · u_los]+ / v_ref
  + w_e · [|e| − σ]+ / e_ref
```

2. 门控：
   - `R > R_hi` 且持续 `tau_dwell` → 进 avoidance；`R < R_lo` → 回 cruise（滞回）。
   - 仅 `R < R_cloud` 时允许向上游请求云端（本任务只置一个 `/cloud_admit` 布尔量，不真的发 HTTP）。
   - `σ(t) = σ_b(t)(1 + κR)`，`σ_b(t) = σ0 e^(−γt)`。
3. `N_switch` 在 `/avoidance_state` 里累计。

`[TODO]`：`w_d, w_v, w_e, R_hi, R_lo, R_cloud, tau_dwell, κ, σ0, γ` 全部由人定。这些是论文里的参数表，必须人定后写进论文 Section IV。

**验收**（不需要真实避障，先验门控逻辑）：

```bash
# 构造 C++ 单元测试，喂 R 序列，验证滞回与 N_switch
ros2 run auv_control test_risk_gate
```

**判据**：

- 喂 `R` 在 `R_lo` 与 `R_hi` 之间来回抖动，`mode` 不切换（滞回生效），`N_switch` 不增。
- 喂 `R > R_hi` 但持续 < `tau_dwell`，不切换。
- 喂单调上升到 `R_hi` 之上并保持，只切换一次。
- `R < R_cloud` 时 `/cloud_admit` 为真，否则为假。

---

## 8 阶段 F：场景与指标

### T16 四场景扩展

**目的**：论文 Table I 的四个场景必须可复现。T10b 已有单障碍与窄通道两个基础场景，这里补齐另外两个，并把场景切换做成 launch 参数。

**改动**：在 T10b 基础上补 `auv_scene_moving.sdf`（横向穿越的移动障碍）与 `auv_scene_channel_degraded.sdf`（窄通道 + 通信退化标记），并加 launch 参数 `scenario:=sparse|channel|moving|channel_degraded`，内部映射到对应 `world_name`。移动障碍用 `gz` 的 velocity command 或 `Trajectory` 插件驱动，参数写进注释。

`[TODO]`：移动障碍速度、穿越时刻、通道退化条件的具体定义由人定；论文写了的场景参数必须与 SDF 一致。

**验收**：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater scenario:=moving spawn_z:=-3.0
```

**判据**：四个场景都能通过 `scenario` 参数起；移动场景下障碍位置随时间变化（`ign topic -e` 或 `/scan` 序列能看出）；场景参数与 `docs/week8/scenario_table.md` 完整版一致。

---

### T17 十指标记录器

**目的**：Table I 的十列全部要有来源，不能事后补。

**改动**：新增 `auv_control/scripts/run_metrics.py`，订阅 `/odom`、`/scan`、`/avoidance_state`、`/cmd_wrench_applied`，一次运行输出一行汇总：

```text
CR, d_min, SR, L, T, E, N_switch, N_cloud, RMSE, SAT
```

十个量的定义写进脚本头部注释，与论文 Section V.A 逐字对应。`E = Σ f_i² Δt` 用 `thruster_i/thrust` 的实际推力平方和，不是指令值。

`[TODO]`：`N_cloud` 在还没有 LLM bridge 时先由 `/cloud_admit` 的上升沿计数代替，T19 接上后改为真实请求数，换的时候不要改列名。

**验收**：单次运行产出 1 行 CSV + 1 份轨迹 CSV。

**判据**：每个指标都有非 NaN 值；`L` 与轨迹积分一致（误差 < 2%）；`E` 在悬停时为正值（推进器在抵消浮力）。

---

### T18 B1-B5 全矩阵跑批

**目的**：把 Table I 填满。

**改动**：新增 `scripts/run_matrix.sh`，循环 5 配置 × 4 场景 × 5 重复，落盘 `results/matrix_YYYYMMDD.csv`。

`[TODO]`：随机种子固定值由人定；每个配置跑 5 次的依据要能说清。

**验收**：

```bash
bash src/auv_control/scripts/run_matrix.sh
wc -l results/matrix_*.csv    # 期望 100 行 + 表头
```

**判据**：

- 100 行齐全，无 NaN，无中断。
- B2−B1 只在 `N_cloud`（和 `T`）上有差异，`d_min/SR` 无差异（这两行本应只差调度）。
- B5−B4 在 `N_switch` 上明确下降（滞回起作用）。
- 若某行出现"B3 的 d_min 反而更小"，先查是不是策略实现相比 B1 引入了新失效，不要直接当结论写进论文。

`[GATE-2]`：全部通过才允许把数字填进论文 Table I。

---

## 9 阶段 G（可选，不进关键路径）

### T19 LLM bridge 与 JSON schema

**目的**：论文 Section III.D 的"自然语言指令 → 结构化控制块"。**优先级最低**，阶段 F 没跑通不要碰。

**改动**：新增 `auv_llm_bridge`，订阅 `/llm/command`（JSON 字符串），校验四字段 `target_depth, surge_vel, yaw_rate, duration`，越界拒绝，发布 `/goal_cmd_vel`。云端服务不在本仓库内。

`[TODO]`：四字段的取值范围与拒绝策略由人定。

**验收**：投喂合法 JSON 与三组非法 JSON（字段缺失、越界、类型错）。

**判据**：合法 JSON 转成正确 `/goal_cmd_vel`；三组非法 JSON 全部被拒绝且有明确 warning；空字符串不导致节点崩溃。

---

## 10 提交规范与门禁

### 10.1 commit 格式

```text
<type>: <what changed>
```

type 只用：`feat` / `fix` / `test` / `docs` / `chore`。**信息里不用逗号**，需要并列用空格或分号。

一个 commit 对应一张任务卡。T10 的每次增益调整单独 commit，信息里写明改了哪个轴、从多少到多少。

### 10.2 每个 commit 前必须过

```bash
colcon build --symlink-install --packages-select auv_control auv_description
git diff --check
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-3.0 enable_controller:=false
```

第三条能正常起、无报错、无 NaN 警告，才算可提交。

### 10.3 不许做的事

1. 不许把 `/odom` 的真值直接说成"EKF 估计"。EKF 是后续独立任务，本单不含。
2. 不许为了通过判据去调判据。判据改了就写在 commit 信息里，说明是数据不支持原门槛。
3. 不许在论文里写本单还没跑出来的数字。Table I 空着，直到 GATE-2 通过。
4. 不许把三维避障的代码留在仓库里当"以后可能用"。只做水平面。

---

## 11 交付物清单

| 交付物 | 路径 | 由哪张卡产出 |
|---|---|---|
| 观测量坐标系结论 | `docs/week8/odom_frame_finding.md` + CSV | T2 |
| 诊断 topic 字段定义 | `docs/week8/controller_state_layout.md` | T5 |
| PID 整定表 | `docs/week8/pid_tuning_table.md` | T10 |
| 场景参数表 | `docs/week8/scenario_table.md` | T16 |
| 指标定义与结果矩阵 | `results/matrix_<日期>.csv` | T17 T18 |
| 每周工作汇报 | `docs/week8/第八周工作汇报.md` | 阶段结束 |

---

## 12 一页速查：先做哪个

如果只有一天时间，按这个顺序：

1. **T9 记录器**——没有 CSV，后面所有定量结论都站不住。`ros2 topic echo` 抓文本只能看方向。
2. **T0 符号验证**——只验"符号跟着翻、角速度收敛"两条，不再要求姿态水平。
3. **T1 控制步长**——RTF 一掉等效增益就漂，阶跃数据全对不准。
4. **T6 + T2**（IMU + frame 判定）——决定 T4 要不要加坐标变换。
5. **T3 分配器优先级**——这条能解释掉"力矩掉了角速度还在"。

T7/T8（深度计、测距）是论文口径的前提，T10b 之后才是避障。**不要跳过 GATE-1 直接做避障**——控制环不稳时做的避障实验，测出来的是控制缺陷，不是方法差异。
