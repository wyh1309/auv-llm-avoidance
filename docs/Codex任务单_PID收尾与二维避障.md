# Codex 任务单：PID 收尾与二维避障

对象：`git@github.com:wyh1309/graduation_project.git`（`main`）
环境：ROS 2 Humble + Gazebo Fortress（Linux，`source /opt/ros/humble/setup.bash`）
编写日期：2026-11-14
最近修订：2026-11-16（第四次，按逐条核验结果改）

**卡片状态标记**（本次修订新增）：标题后标 `[已 commit]` / `[进行中]` / `[已作废]`，**没标的默认未开始**。第三轮修订之后已经看不出哪条还有效，加这一列就是为了解决它。被推翻的旧结论不删，在原处标 `已作废`，当前结论写在它上面。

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

### 1.4 坑三：传感器只接了一半

`auv.xacro` 原本只有 8 推进器、浮力、水动力和 OdometryPublisher。截至 `1bd8afd`（rebase 后的哈希，原 `f4f46b1`），IMU 已接入（`type="imu"`、`update_rate` 100、`/imu/data` 桥接），但**验收未过**：静置时 `angular_velocity` 三轴都被一个伪量污染，`|ω_x|` 约 1.60 rad/s、符号随启动翻转，而同轴 `/odom` 只有 −0.0006、姿态 `r_x` 全程不动；`linear_acceleration.y` 还多出 ±2.22 并与 `ω_x` 同步翻号。`orientation` 与 `a_x`/`a_z` 是干净的。详见 T6b。深度计与水平测距都还没有。

另一处容易搞混的地方：`ignition-gazebo6-imu-system` 与 `ignition-gazebo6-sensors-system` **不是替换关系**。IMU 由 imu-system 发布，sensors-system 只管相机与 `gpu_lidar` 这类渲染传感器。world 里必须两个都在：T6 要前者，T8 的 `gpu_lidar` 要后者。只留 sensors-system 时 `/imu/data` 直接静默，样本数为 0。

控制器现在吃的是 `/odom` 真值，论文 Section III.C 却写着"IMU σ≈0.01、压力深度计、前视声呐"。阶段 C 补上，论文那句话才立得住。

**推进器符号陷阱（2026-11-20 核查）**：历史上所有经过
`/cmd_wrench -> thruster_allocator -> /thruster_i/thrust` 的测试，都必须考虑
分配器可能输出负推力，不能默认负值被截断为零。E 核查直接读取
`thruster_1_prop_joint` 的 `Joint::Velocity(ecm)`，得到 `+10/-10 N` 分别为
`+392.837/-392.837 rad/s`，`+5/-5 N` 分别为 `+277.778/-277.778 rad/s`，
因此当前 Fortress Thruster 插件支持反向角速度指令。E 的机体加速度列因连续切换工况、未重新静止已作废，不能作为反向推力交付的证据。
受此项历史假设影响的条目复核状态：T0 开环基线已知经过分配器，最终模型口径仍应注明；T2 frame 判定的有效性数据和结论已完成（见 `docs/week8/odom_frame_finding.md`，提交 `eed5476`）；T0b 已重做多项推进器测试，但 H 的横向角速度串扰门槛未通过且与早期结果冲突，**不得标为整体通过**；T6b 已完成推进器结构二分，但带载 IMU 与物理惯量拟合仍未验收，**不得标为整体通过**；T1/T10 等闭环实验需在分组饱和策略完成后按实际执行器输出记录。直接向单个 `/thruster_i/thrust` 发正负值的测试不属于分配器符号假设。E 仅证明桨关节角速度支持反向，不证明反向推力幅值。

### 1.5 不可违背的三条

1. 不改 `auv.xacro` 里的物理参数（质量、惯性、浮力体积、推力上限），除非任务明确要求。
2. 不引入新依赖包（除 `ros_gz_interfaces`、`tf2`、`tf2_geometry_msgs` 这类同源包）。
3. 不在控制器里写死任何增益，一律走 `controller.yaml`。
4. 改任何参数前先查 `docs/week8/model_parameters.md`：类 1/2 不许直接改，类 3 必须走标定流程，类 4 可以调但必须重新验证不可观测性。

---

## 2 任务依赖图

```text
阶段A  T0 观测基线 ── T1 控制步长 ── T2 frame 判定（自洽，不依赖传感器）
                                          │
阶段B                    T3 分配器 ── T4 微分滤波 ── T5 诊断topic
                                          │
阶段C      T6 IMU ── T6b 伪量定位（旁路，不挡关键路径）── T7 深度计 ── T8 水平测距
                                          │
阶段D        T9 阶跃记录 ── T10 按轴整定 ── T10c 速度转向环  [GATE-1]
                                                        │
阶段E   T10b 场景 ── T11 骨架 ── T12 APF(B1) ── T12b APF(B2) ── T13 改进APF(B3) ── T14 VO(B4) ── T15 风险门控(B5)
                                                        │
阶段F           T16 四场景扩展 ── T17 十指标 ── T18 B1-B5 跑批  [GATE-2]
                                                        │
阶段G（可选）              T19 LLM bridge
```

`[GATE-1]`：姿态三轴与深度都通过整定判据，才允许进避障。避障层依赖控制环稳定，否则测出来的是控制问题不是避障问题。
`[GATE-2]`：B1-B5 跑出完整 CSV 且无 NaN、无中断，才允许把数字写进论文。

### 2.1 实际执行顺序（2026-11-16 三次调整，优先遵守）

编号只为互相引用，执行顺序按这里：

```text
T0（已 commit） → T9v1（已 commit） → T6 IMU（进行中） → ┬ T6b 伪量定位（诊断，可能停在"写结论"）
                                                        └ T2 frame 判定（已解耦，不等 T6b）
                                   → T1 → T3 → T5 → T9v2 → T4 → T10 → T10c 速度与转向环
```

**T6b 与 T2 现在是并行的两条线**，T2 不再等 T6b。理由见下面第 6 条。

六处调整的理由：

1. **T0 不悬置，现在就验收并 commit**。T0 的判据已改成定性（符号翻转 + 角速度收敛），Codex 那一次的观测已经满足这两条。它的交付物是脚本加"yaw 符号链正常"这个结论，不需要 CSV。定量复核（`+0.3` 与 `−0.3` 是否真不对称）另算，不阻塞 T0。
2. **T9 拆成 v1/v2，v1 不依赖 T5**。原写法让 T9 订阅 `/controller_state`，可那个 topic 由 T5 创建、T5 在阶段 B——按原样提前，T9 会卡在没有 topic 上。v1 只订 `/odom`（时间、姿态、角速度、深度），够 T0 复核和 T2 判定用；v2 等 T5 完成后再加诊断列。
3. **T6（IMU）提到 T2 之前**——**此条已作废，见第 6 条**。原理由：T2 要把 `/odom` 的角速度定性到某个坐标系，最干净的判据是拿 IMU 的机体系角速度做真值对比。这个理由在 IMU 可信的前提下成立，但 T6b 查出 x 转动通道有伪量，前提没了。
4. **T1 挪到 T2 之后**。T1 改 dt 会让控制律随之变化，先定死观测量（T2）再改步长，免得两件事混在一起分不清是哪边。
5. **T6b 紧跟 T6，T10c 插在 T10 之后**。T6b 的定位已从"恢复配置"改为"定位伪量"（配置恢复降为它的第 1 步）。T10c 补速度与转向闭环，是阶段 E 的前提——当前 `on_cmd_vel` 只读 `linear.x/y` 乘 `surge_gain` 当开环力发，`angular.z` 根本没被读取，不补这一环，T11 契约里的 `(vx, vy, wz)` 落不了地。

6. **T2 从 T6/T6b 的依赖里摘出来（2026-11-16 四次调整）**。这是本次最值钱的一改。T6b 查出 `angular_velocity.x` 被一个幅值 1.6、符号随启动翻的伪量污染，而 T2 的区分度恰好主要落在 `diff_x`——继续按原顺序排，T2 会被一个与它无关的故障挡住，T4 的"要不要加坐标变换"跟着挂起，阶段 B 整条线停摆。

   解法是 T2 换方法：**把 `/odom` 自己的四元数求导**，同时构造机体系与世界系两个参照，自洽、不需要外部真值。T2 要回答的问题本来就不需要 IMU，上一版把它绑在 IMU 上是过度耦合。

   副作用：T6b 现在**可能停在"写结论"而不产出修复**（如果伪量来自 Fortress 的 Imu system 实现，那不是本项目能修的）。所以不能让关键路径压在它上面。IMU 在论文里的作用是 Section III.C 的感知配置依据与 EKF 输入，`orientation` 与 `linear_acceleration` 的 x/z 都是干净的，y 加速和三轴角速度待定——**这个缺口要在论文里写清，不许含糊**。

### 2.2 从实测得到的三条物理事实（2026-11-15）

**一、开环状态下 AUV 必然上浮。** T9v1 在 `spawn_z=-4.0`、`enable_controller:=false` 下记到稳态 `vz ≈ 0.29 m/s`——12.5 s 内 `z` 从 −2.755 升到 +0.912，折 0.293 m/s，与 `2.3544 = 30.4 v²` 解出的 0.278 对得上。净正浮力 2.3544 N 没有人去配平，控制器关着就没有深度前馈那一项。

2026-11-20 复核后采用完整质量账：排水体积 `0.012240 m^3`，模型总质量
`11.990 kg`，净浮力 `2.4525 N`，正浮力比例 `2.09%`。偏航实验 z 列
70 点线性拟合得到上浮终速 `0.29153 m/s`、`R^2=0.99999999`；按
`zWabsW=30.4` 预测 `0.28403 m/s`，偏差 `2.6%`。因此垂向浮力与垂向二次
阻尼互相印证，均可信。正浮力是设计上的开环特性，不是缺陷，但它直接导致
此前多次实验出水。

推论：**任何超过 10 s 的开环实验都会浮到接近水面**。定深类实验（T10 的深度整定、T11 起的避障）必须把深度环打开，不能靠"水够深"来兜。深水开环实验从 `z=-8` 起算的有效窗口约为 `22 s`，并且窗口必须始终满足 `z < -1.5`。

测试规范：本模型无法在开环下完全静止；任何“等待静止”的判据不得包含垂向
速度 `w`。只能要求线速度 `x/y` 分量和三轴角速度连续 2 s 小于 `1e-3`，
同时记录 `w` 是否稳定在约 `0.29 m/s` 的上浮终速。

**上浮叠上倾角，还会带出水平漂移。** T9v1 的数据里 `x` 从 0.02360 走到 0.02541（0.06 s，`dx/dt ≈ 0.030 m/s`），同一段 `vx` 报 0.065，两者不等。按 pitch = −8° 做旋转，`0.99 × 0.065 − 0.138 × 0.266 ≈ 0.028`，与 `dx/dt` 吻合——pitch 为负时 sinθ 也为负，这一项是减不是加（上一版写成加号，算出来是 0.101，与结论对不上）。这说明 `/odom` 的 `twist` 是**机体系**速度、`pose` 是世界系。

机理：机体倾 −8°，世界 z 方向的净浮力 2.3544 N 在机体系分解出 `2.3544 × sin8° ≈ 0.33 N` 的 x 分量，这个分量把机体往前推。所以开环时看到的"平移"不是推力分配错了，是**一边上浮一边前进**，姿态几乎不变，视觉上就像平动。

注意：本节由位置差与速度推导的是 `twist.linear` 的坐标系；T2 实测判定的是 `twist.angular` 的坐标系。两个字段可能使用不同坐标系，不能混用这两个结论。

推论：**开环状态下不存在定点悬停**。做避障实验时，"静止起步"这个前提要由深度环和姿态环来保证，不能默认成立。

**二、`pitch` 停在 −8.1° 是一个静态平衡角，既不是振荡也不是漂移（2026-11-15 二次更正）。**

15 s 的完整序列把这件事定死了：t = 0.46 到 12.96 这一段，`r_y` 始终在 ±0.005 内（多数帧只有 ±0.0002），`pitch` 恒定在 −0.1415 rad。**角速度为零、姿态不动**，机体稳定地停在 −8.1° 这个角上。

前两版的判断都作废：

- 初版写"yaw 激发俯仰振荡、欠阻尼压不住"，错。
- 第二版写"以 −1.18°/s 匀速下沉"，也错——那是拿相隔 0.02 s 的两帧外推趋势，两帧里数值不变是必然的。

真实情况是静态平衡：整浮力作用在浮心、整重力作用在重心，两者净力几乎抵消但力矩不抵消，因为作用点不同。

按 xacro 的实际几何算（`body_mass` 10.47 kg + 浮力链接 0.01 kg + 8 × 0.19 kg 推进器，合计 12 kg）：

- 推进器 x 坐标之和 = 0.18 + 0.18 + 0.08 + 0.08 − 0.13 − 0.13 − 0.22 − 0.22 = −0.18 m。`urdf2sdf` 把 8 个 fixed joint 集总进 `base_link` 之后，系统重心 x = 0.19 × (−0.18) / 12 = **−2.85 mm**；
- 推进器 z 坐标之和 = 0.04，再加上浮力链接自身的 0.01 × 0.02，重心 z = **+0.65 mm**；
- 浮心固定在 (0, 0, 0.02)，于是 r = CoB − CoG = (0.00285, 0, 0.01935)。

由此得：平衡角 tanθ = −0.00285 / 0.01935 → **−8.38°**（实测 −8.1°）；恢复刚度 120.07 × 0.01956 = **2.349 N·m/rad**；**把姿态压平需要的稳态力矩 = 2.349 × sin8.38° ≈ 0.342 N·m**。

上一版写的 0.0065 N·m 是拿**净浮力** 2.3544 N 乘偏置算出来的，差了 50 倍。正确做法是整浮力 120.07 N 与整重力 117.72 N 各自在作用点取矩：净力几乎抵消，力矩不抵消。

**这样一来，"另一个力矩来源"这个问题也关掉了**：来源就是推进器集总造成的重心 x 偏置 2.85 mm，而浮心 x = 0。候选里猜的"水动力作用点偏移"不是主因——Hydrodynamics 按 `base_link` 质心施力，对重心基本不产生力矩。xacro 第 62 行那句"重心刚好在原点"只对未集总的 `base_link` 成立，合并 fixed joint 之后就不成立。

这个静止角不影响 T0 判据，但 **T2 仍然要做**——它要回答的是 `/odom` 的 twist 在哪个坐标系，不是解释这 8°。

**三、15 s 的开环测试会出水，出水段的数据全部作废。**

同一段序列里 `z` 从 −2.755 升到 +0.912（t=12.96），`t=13.46` 到 **1.041**。水面在 z=1.2，机体半高约 0.21，所以 13.4 前后已经开始部分出水。

之后的四行：`z` 从 1.041 掉到 0.969、0.886、0.857（**开始下沉**），`pitch` 从 −0.05 甩到 +0.227 再回落，`r_y` 打到 +0.682 / −0.350。浮力被空气密度削掉，机体掉回来，姿态跟着乱摆。

`|r_y| > 0.1` 的点共 84 个，占 751 行的 11.19%，**全部落在 t > 13.3 这一段**。前 13 秒是干净的，后 1.7 秒是废数据。

硬约束：**开环单次不超过 10 s**。10 s 上浮约 2.9 m，从 −4 到 −1.1，仍在水下且留 2.3 m 余量。不要为了凑行数把时长拉长。

这个倾角本身不违反 T0 判据（那条只看符号翻转和收敛），但有两处后果：

- 前视声呐若按机体系水平安装，实际扫描平面会斜约 8°；
- 论文里"定深平面内水平避障"要写清是机体系水平面还是世界水平面。

倾角来源已经定了（上一条的几何推导：推进器集总使重心 x = −2.85 mm，浮心 x = 0），不必再悬着。但**压平它不是"0.37° 误差"那么轻松**：需要 0.342 N·m 的持续力矩，而 pitch 通道现在 `kp = 1.00`、`ki = 0`，纯 P 下的稳态误差是 0.342 / (1.00 + 2.349) = 0.102 rad ≈ **5.85°**，离 T10 的 1° 门槛差得很远。这件事归 T10 处理（给 pitch 加 ki），见 T10 卡。

---

## 3 阶段 A：把观测做干净

### T0 建立定深单轴标定基线 [已 commit 67a05ad]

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
- 原判据里那条"roll/pitch 全程 < 2°"**作废**。但作废的理由要说准：**俯仰不是 yaw 指令激发的**。纯 yaw 分配取 (+, −, −, +)，四个 `τ_y` 分量精确抵消（+0.00707 − 0.00707 + 0.00707 − 0.00707 = 0）。上一版"水平推进器轴心在 z=0.01 m 处偏心所以会产生 `τ_y`"的说法是错的。实测那 8° 是 CoB/CoG 偏置造成的静态配平角（见 2.2 节的几何推导），跟给不给 yaw 力矩无关。拿姿态角上限去判这张卡，等于用一把和被测物理无关的尺子。
- 这两个数只作记录，留给 T2 解释角速度与 yaw 变化率的偏差，留给 T10 看姿态环的初值。

**关于 2026-11-15 那一次的结论**：

- 符号翻转已观察到，满足第一条。
- 角速度在 5 s 内是否"趋近有限值"没有连续数据支撑，但 `min=-0.3339 / max=0.0671` 没有发散迹象，按第二条放行。
- **因此 T0 可以 commit**，交付物是 `baseline_sweep.sh` 加"yaw 符号链正常"这个结论，不需要等 CSV。
- `+0.3` 档峰值 0.067、`−0.3` 档 −0.334 看着像五倍不对称，但这个数不能信：采样零散、时间轴没对齐、两档不是同一段连续记录。**这一项单独挂账**，等 T9v1 出 CSV 后重跑一次再判，**不写进 T0 的验收条件**，也不许现在拿它改增益。

**不做**：这一轮不改任何增益。

---

### T1 控制步长改用真实仿真时间 [已有实现复测通过 86dccbf；L1 2026-11-21]

**目的**：让 PID 的 `dt` 与实际仿真推进同步，避免 real-time factor 变化时等效增益漂移、实验不可复现。

**前提（重要，别搞反）**：Gazebo 侧会创建 root `/clock`，但本环境的
`ros_gz_sim/gz_sim.launch.py` 不会自动把它桥接到 ROS。`gz_thruster_bridge.yaml`
中必须有且只能有一条 `/clock` 的 Gazebo→ROS bridge；启动后用
`ros2 topic info /clock` 确认 ROS 侧 publisher 数为 1，不能重复添加。

需要区分的一种情况：`ros2 topic list` 里有 `/clock` 不等于有数据。bridge 进程只要活着就会注册 publisher，但仿真没跑时不会有消息。判断有没有数据流用：

```bash
ros2 topic info /clock          # 看 publisher 数量
ros2 topic hz /clock            # 至少等 2~3 秒再判断，不要按一下就 Ctrl-C
```

**先量 RTF，再决定要不要动这里**：`max_step_size` 0.001 + `real_time_update_rate` 1000，这个模型不大，RTF 很可能本来就贴着 1.0。先跑一次 `ros2 topic hz /odom` 和 `ros2 topic hz /clock`，如果 `actual_dt` 已在 `0.02 ± 0.002` 且不掉帧，本卡降级为预防性修复，可以往后排；真正要紧的是 T8 的 lidar 渲染上线之后和 T18 跑批时。

还要补一句 §1.3 漏掉的：RTF 掉下来影响的不只是 I 项的等效增益。仿真时间里的控制频率本身会变成 `50 × RTF` Hz，P/D 的离散带宽跟着一起变。

**改动**：

1. 先明确 `dt` 的权威来源：**用 odom 两帧 `header.stamp` 之差**，定时器周期只作为钳位上下界的基准。两者在 50 Hz 对齐时相等，断流或抽帧时不等——以 odom 为准，因为 PID 的输入就是 odom。
2. `dt` 钳位到 `[0.5 × control_period_, 3 × control_period_]`，防止断流恢复时出现过大步长。
3. **不要在 `rclcpp::Node` 上找 `create_timer` 成员——Humble 没有。** `node.hpp` 里只有 `create_wall_timer`。要跟随仿真时钟，得用自由函数：

```cpp
timer_ = rclcpp::create_timer(this, get_clock(),
  rclcpp::Duration::from_seconds(control_period_),
  std::bind(&DepthAttitudeController::on_timer, this));
```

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

**判据**：

- 每仿真秒控制迭代次数 = `control_rate ± 2%`；
- 人为把 RTF 压到 0.5 后，该次数不变；
- `dt` 恒为 `0.02 ± 0.002`，断流恢复时被钳位在 `[0.01, 0.06]`。

原判据把 `dt` 数值当成 RTF 的函数；实测 `dt` 由仿真时间戳决定、与 RTF 无关，
数据不支持原判据。真正需要验证的是每仿真秒的控制迭代次数。

**不做**：不改任何增益；不重复加 clock 桥接；不动 URDF 物理参数。

---

### T2 判定 `/odom` 的 twist 到底是哪个坐标系 [已验收 eed5476]

**目的**：把"力矩与角速度方向不一致"定性。**这一步只做测量和判定，不改控制律，也不改增益。**

**前置（2026-11-16 改：本卡不再依赖 T6/T6b，可与 T6b 并行）**：上一版要求"IMU 静置角速度已经可信"才能开工。但 T6b 查出 x 转动通道被一个幅值 1.6 的伪量污染，而本卡的区分度恰好主要落在 `diff_x`——继续等 IMU，T2 会被一个与它无关的故障无限期挡住，T4 的"要不要加坐标变换"也跟着挂起。

**本卡要回答的问题不需要 IMU**：把 `/odom` 自己的四元数求导，就能同时构造出机体系和世界系两个参照。

T0 证明了开环压不平姿态（俯仰恒定停在 −8.1°，是静态配平角不是振荡），所以"把姿态压到接近水平再近似"这条路走不通——但改用四元数求导之后，本来就不需要姿态水平。

**方法**（自洽、无外部真值依赖、不受 IMU 故障影响）：

取相邻两帧 `/odom` 的四元数（50 Hz，Δ = 0.02 s）：

```text
q̇ ≈ (q(t+Δ) − q(t)) / Δ
ω_body  = 2 · vec(q* ⊗ q̇)
ω_world = 2 · vec(q̇  ⊗ q*)
```

然后把 `twist.angular` 分别与这两个比，哪个对上就是哪个。

> 这一条和 §10.3 "不要用相隔 0.02 s 的两帧外推趋势"**不冲突**，区别要写明:那条禁的是**把两帧差值外推成趋势**（第二版"以 −1.18°/s 匀速下沉"就是这么错的）；这里算的是**瞬时速率，并立刻与同一时刻的另一个瞬时量比对**，不外推、不跨时段推论。接手的人容易误以为违反纪律而不敢做。

两个参照只差一个 `R(φ,θ,ψ)`，所以判定是确定的：`twist.angular` 等于哪一个，`/odom` 就是那个系。

**三个实现细节，不写下来一定会踩**：

1. **四元数符号歧义必须先处理**。`q` 与 `−q` 表示同一个旋转，插件在相邻两帧之间可能翻号。一旦翻号，`q(t+Δ) − q(t)` 会算出一个约 `2/Δ = 100 rad/s` 的巨大假值。做差之前先判：若 `dot(q(t), q(t+Δ)) < 0`，把 `q(t+Δ)` 整体取反再做差。**这一条是本卡最容易出的错**，而且错了之后数值大得离谱，很容易被误当成"第三行：量级远超合理范围"而误判成插件有问题。
2. **先归一化**。`/odom` 的四元数不保证严格单位模长，用之前归一化，否则 `ω` 会带一个随模长漂移的比例误差。
3. **约定写明**。ROS 的 `geometry_msgs/Quaternion` 存的是 `(x, y, z, w)`，而上面公式里 `q` 按 `(w, x, y, z)` 写、表示**机体→世界**的旋转。`q* = (w, −x, −y, −z)`，`vec(·)` 取后三个分量。实现时在注释里把这三句抄一遍，免得后面的人换库时弄反。

**改动**：**不要新建 `odom_probe.py`**。`imu_odom_compare.py` 已经做了按时间戳配对（±15 ms）并写出三列 diff，缺的是姿态列、四元数求导量和 `ψ̇` 的统计量。在它上面扩列，避免两个脚本并存、口径各自漂。扩列后固定为：

```text
t, yaw, pitch, roll,
r_odom_x, r_odom_y, r_odom_z,
w_body_x, w_body_y, w_body_z,
w_world_x, w_world_y, w_world_z,
d_body_x, d_body_y, d_body_z,
d_world_x, d_world_y, d_world_z,
r_imu_x, r_imu_y, r_imu_z
```

`d_body_* = r_odom_* − w_body_*`，`d_world_* = r_odom_* − w_world_*`。IMU 三列保留但**只作记录，不进判据**——等 T6b 结论出来后再回头看它是否与本卡结论一致。

`[VERIFY]`：人执行（结论由人拍）。

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-4.0 enable_controller:=false
# yaw 力矩从 0.3 提到 2.0，理由见下面的"区分度"一段
timeout 10 ros2 topic pub --rate 10 /cmd_wrench geometry_msgs/msg/Wrench \
  "{torque: {z: 2.0}}"
ros2 run auv_control imu_odom_compare --duration 10 --out ~/auv_ws/logs/t2_frame.csv
```

> 上一版这条写的是 `--ros-args -p duration:=10.0 -p out:=...`，**会直接报错**。`imu_odom_compare.py` 用的是 `argparse`（`--duration` / `--out`），不是 ROS 参数。`step_logger.py` 同理。扩列时不要顺手改成 ROS 参数——两个脚本的调用口径要一致，而且 `argparse` 对一次性采集脚本够用。

`duration` 取 10 s 不是 15 s：§2.2 第三条的硬约束——开环单次超过 10 s 会出水，出水段数据全废。

**区分度（这一段决定激励给多大，不要照抄上一版的 0.3）**：

判定靠 `d_world_x ≈ −sinθ · ψ̇`（若 `/odom` 是世界系，这一项为 0 而 `d_body_x` 非 0；反之相反）。pitch = −8.1° 只给出 `sin8.1° = 0.141` 的折减，所以 `ψ̇` 必须够大：

- yaw 阻尼 `nRabsR = −5.0`，稳态 `ψ̇ = √(τ_z / 5.0)`。
- `τ_z = 0.3`（上一版）→ `ψ̇ = 0.245 rad/s` → 区分量 `0.141 × 0.245 = 0.035 rad/s`，门槛 0.02 只剩 1.7 倍余量，太薄。
- `τ_z = 2.0` → `ψ̇ = 0.632 rad/s` → 区分量 `0.141 × 0.632 = 0.089 rad/s`，是门槛的 4.5 倍。

2.0 N·m 仍在 yaw 作动上限内（纯 yaw 分配的理论上限约 5.8 N·m），`/thrust_saturation` 应保持 1.0。顺手记一下 `scale`，如果它掉到 1 以下说明伪逆分配没走到最优模式，那是 T3 的料。

**判据**：

先过**有效性门槛**，否则结论恒真——静态姿态下 `ω ≈ 0`，两种假设算出来的 diff 都是 0，"< 0.02 rad/s"会无条件通过，那不构成证据：

- 两组 diff 的 x 轴比值 `abs(d_body_x) / abs(d_world_x) > 1`；
- 两组中较大的 x 轴分量 > 0.05 rad/s；
- `|pitch|` 均值 > 5°；
- 三条均满足才进入坐标系判定。原先的 `r_odom_z RMS > 0.3 rad/s` 门槛未满足，
  但实测 pitch 约到 −13.4°，按分量本身的新判据达到要求；原门槛不再作为本卡判据。

满足门槛后看两组 diff 的窗口均值（逐帧比会被抖动淹掉，取 1 s 滑窗）：

| 观测 | 结论 | 下一步 |
|---|---|---|
| `d_body_*` 三轴 < 0.02，而 `d_world_x` ≈ 0.089 | `/odom` 是机体系 | T4 只做滤波，不加旋转 |
| `d_world_*` 三轴 < 0.02，而 `d_body_x` ≈ 0.089 | `/odom` 是世界系 | T4 用四元数把 ω 转到机体系 |
| 两组都不小于 0.02，或量级远超合理范围 | 都不是，查 `/odom` 实际来源插件（`OdometryPublisher` 的 `<dimensions>3D</dimensions>`） | 停下先给结论，别改代码 |

**先验预期（写出来是为了防止自我验证，不是结论）**：§2.2 第一条已经从位置差与速度的关系推出 `twist` 大概是机体系（`0.99 × 0.065 − 0.138 × 0.266 ≈ 0.028`，与 `dx/dt ≈ 0.030` 吻合）。所以第一行是预期结果。**但那段推导只有 0.06 s 的样本，不足以定论**，本卡要用 10 s 的连续数据重新判。如果结果落在第二行或第三行，按数据走，不要去迁就 §2.2 那段。

**产出**：`docs/week8/odom_frame_finding.md`，含 CSV 路径、判据支撑行和判定结果。实测 `abs(d_body_x)/abs(d_world_x)=115.48`，较大 x 分量 `0.057847 rad/s`，平均 `|pitch|=13.064991°`；判定 `/odom twist.angular` 为世界系，T4 应反旋转到机体系。提交 `eed5476`。注意本结论不外推到 `twist.linear`。

---

### T2b 执行顺序说明：IMU 卡片提前 [已作废 2026-11-16]

原内容：T6 是 IMU，编号在阶段 C，但按 2.1 节的顺序**它必须排在 T2 之前**；T6b 同样排在 T2 之前，因为 IMU 数据得先可信，才谈得上拿它当参照去判 `/odom` 的坐标系。

**整张卡作废**。T2 已改为用 `/odom` 四元数求导自洽判定，不再需要 IMU 当参照（见 T2 卡与 §2.1 第 6 条）。T6 仍然要做——它是论文 Section III.C 的依据和 EKF 输入——但它不再是 T2 的前置。两条线并行。

---

## 4 阶段 B：控制通道

### T3 分配器饱和时保住深度与姿态通道 [已验收 2026-11-21]

**目的**：现在 `thruster_allocator` 的饱和处理是全局等比缩放：

```cpp
scale = std::min(scale, limit / std::abs(thrusts[i]));
thrusts *= scale;
```

任一推进器撞限幅，**全部 8 个推力（包括配平浮力的 `force.z`）一起缩小**。yaw 一大机动就把深度带跑，这解释了"力矩掉了但角速度还在"。

**改动**：

先分清两件不要混的事：**加权伪逆**（给六个通道不同权重求逆）和**饱和处理**（限幅之后怎么缩）是两个独立环节，本卡只动后者。

1. 饱和处理按通道分组缩放，不用全局等比。分配矩阵接近块分离：水平四推 (T1, T2, T7, T8) 主要出 `{Fx, Fy, Mz}`，垂四推 (T3, T4, T5, T6) 只出 `{Fz, Mx, My}`，交叉项仅 ±0.007。所以让两组各算各自的 `scale`，比全局 0.5 权重更干净、也更好解释，不会让一组把另一组拖下水。
2. 新增发布 `/cmd_wrench_applied`（实际施加的六维 wrench），`/thrust_saturation` 保持。

`[TODO]`：两组的缩放顺序（先保深度姿态组再削水平组，还是反过来）由人定，写进参数而不是硬编码。

**验收**：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-3.0 enable_controller:=false
# 符号别搞反：控制器实际用的是 -net_buoyancy_，配平量是 −2.3544
# 给正值等于把净浮力加倍，饱和测试的结果会被这条误导
ros2 topic pub --rate 10 /cmd_wrench geometry_msgs/msg/Wrench \
  "{force: {z: -2.3544}, torque: {z: 5.0}}"
ros2 topic echo /cmd_wrench_applied
ros2 topic echo /thrust_saturation
```

**判据**：

- `scale` 降到 1 以下时，`/cmd_wrench_applied` 的 `force.z` 仍在请求值的 95% 以上。
- `force.z` 偏差 > 5% 而 torque 明显下降，说明优先级生效。
- 空载（只给 `force.z`，无力矩）时 `scale` 回到 1.0。

实现记录：水平推进器 `(1,2,7,8)` 与垂向推进器 `(3,4,5,6)` 分别计算并施加 scale；保留 `/thrust_saturation` 作为两组 scale 的较小值，新增 `/thrust_saturation_horizontal`、`/thrust_saturation_vertical`，并通过分配矩阵反算发布 `/cmd_wrench_applied`。独立缩放后会留下小的组间交叉项，实际 wrench 以 applied topic 为准。

验收输入 `force.z=-2.3544 N, torque.z=20.0 N m` 的结果：水平 scale `0.277186`、垂向 scale `1.0`、全局 scale `0.277186`；applied `force.z=-2.3544 N`，applied `torque.z=5.54372 N m`。因此水平组饱和时配平力没有被同比缩小。重放脚本：`ros2 run auv_control test_allocator_groups /tmp/t3_allocator_groups.csv`；原始记录：`logs/t3_allocator_groups.csv`。

---

### T4 D 项滤波，并按 T2 结论决定是否加坐标变换 [实现完成；验收未通过 2026-11-21]

**目的**：`Pid::update` 里 D 项直接用 `twist.angular` 原始值，50 Hz 微分会把噪声整个打进力矩；若 T2 判定为世界系，还要先把角速度转到机体系。

**改动**：

1. `pid.hpp` 增加一阶低通：`rate_f = α·rate + (1−α)·rate_f`，`α` 由 `d_filter_tau` 决定。
2. 若 T2 结论为世界系：在 `on_odom` 里用四元数把 `twist.angular` 旋转到机体系再存。
3. 三个姿态律的 D 项都走滤波后的量。

本轮用 `d_filter_tau=0.03 s` 作为验证值（任务单建议范围 `0.02--0.05 s`），`α = dt/(tau+dt)`；该滤波时间常数尚未由系统辨识定稿。

**验收**：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-3.0 enable_controller:=true
ros2 topic echo /controller_state   # 看 raw rate 与 filtered rate
```

**判据**：静止悬停时，滤波后角速度的标准差 ≤ 原始值的 1/3；阶跃时滤波后信号相位滞后不超过 0.1 s。

实现将 T2 确认的世界系角速度用姿态四元数反旋转至机体系，roll/pitch/yaw 三轴 D 项统一使用低通后的机体系角速度。一次性复测脚本 `ros2 run auv_control measure_d_filter` 自行启动 headless 仿真、等待后采集 10 s；CSV 位于 `logs/t4_d_filter/rates.csv`。窗口 sim-time `16.926--28.766 s`，593 点，`dt=0.020 s`。raw 标准差 `(2.209e-9, 1.724e-8, 1.699e-8) rad/s`，filtered/raw 比 `(1.0192, 0.9978, 1.0343)`，没有达到 `≤1/3`；原始变化接近数值精度底，故该工况没有可用角速度噪声供滤波验证。离散滤波 90% step response 为 `0.100 s`，处于任务单延迟上限，未测得真实闭环阶跃的相位差。T4 实现已接入，但验收未通过，暂不据此声称噪声抑制有效。

---

### T5 控制器诊断话题 [实现完成 2026-11-21]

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

字段顺序已定并写入 `docs/week8/controller_state_layout.md`，后续记录脚本按该布局读取。

**验收**：

```bash
ros2 topic hz /controller_state     # 期望 ≈ 50 Hz
ros2 topic echo /controller_state --once
```

**判据**：频率与 `control_rate` 一致；`yaw_error` 与 `desired_yaw − yaw_est` 数值一致；`saturation_scale` 与 `/thrust_saturation` 同值。

实现说明：`r_filtered` 在 T4 前发布 raw 值；`mode=0`、`cloud_admit=0` 是对应功能尚未接入时的显式默认值。applied wrench 和 scale 由 T3 分配器 topic 输入。验收脚本采样 3 s 得 149 帧（49.667 Hz），数组长度固定 14，yaw_error 自洽，`actual_dt` 最小/最大均为 `0.020000 s`。原始 CSV：`logs/t5_controller_state.csv`。

---

## 5 阶段 C：补感知

### T6 加 IMU [静置验收通过 a51f9f7；T6b 带载/模型问题另列]

**执行顺序**：按 2.1 节，本卡**提前**到 T0 之后、T2 之前做。没有它 T2 判不了。

**目的**：提供机体系角速度与姿态，作为 EKF 输入，也是论文 Section III.C 那句话的依据。

**改动**：

1. `auv.xacro` 在 `base_link` 下加 `type="imu"` 传感器，`update_rate` 100，`<topic>imu/data</topic>`。
2. 噪声参数做成 xacro property，默认 `σ_gyro = σ_accel = 0.01`。
3. `gz_thruster_bridge.yaml` 加 `ignition.msgs.IMU ↔ sensor_msgs/msg/Imu`，`GZ_TO_ROS`。
4. world 里 `ignition::gazebo::systems::Imu` 与 `ignition::gazebo::systems::Sensors` **两个都要在**。IMU 由前者发布，后者只管 `gpu_lidar` 这类渲染传感器。把 `Imu` 换成 `Sensors` 之后 `/imu/data` 直接没有 publisher，样本数为 0。

静置验收记录：`docs/week8/imu_gyro_fault.md` 的速度环对照表报告 `p_gain=0.001` 下 5 次三轴 RMS 均 `<0.05 rad/s`，可作为 T6 静置 smoke test 通过证据。该文档另有 `I=2e-6` 五次重复为 `0/5` 的记录，两者口径存在冲突；因此这里只标记传感器静置接入验收，不代表 T6b 故障定位/带载验收完成。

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
- `/imu/data` 的 `angular_velocity` 与 `/odom` 的 `twist.angular` 在同一时刻对比，作记录。**但这条已经不能当 T2 的独立证据**：T6b 查出 x 转动通道被一个幅值 1.6 的伪量污染，而 T2 的区分度恰好主要落在 `diff_x`。在 T6b 给出结论之前，这条对比在 x 轴上无效，y/z 轴可用。T2 已改为不依赖 IMU（见 T2 卡），不要再等这条。

---

### T6b 定位 IMU 伪量（旁路，不挡关键路径）

**目的**：T6 的接入已经提交（`1bd8afd`），但验收没过。本卡要回答的是"那个幅值 1.6、符号随启动翻的伪量从哪来"。配置恢复只是第 1 步，不是本卡的目的。

**定位变更（2026-11-16）**：本卡**不再是 T2 的前置**。T2 已改为用 `/odom` 四元数自洽判定，不需要 IMU（见 T2 卡与 §2.1 第 6 条）。本卡结论可能是"Fortress 的 Imu system 实现问题，本项目不修"，所以不能让关键路径压在它上面。

**改动**：

1. world 同时保留 `Imu` 与 `Sensors` 两个 system。**注意：这是为 T8 的 `gpu_lidar` 准备的，与本故障无关**，不要当成修复手段（理由见下面"补一条排除项"）。
2. `auv.xacro` 恢复 `σ_gyro = σ_accel = 0.01` 的噪声块，`update_rate` 回到 100。
3. 这三处的实验残留现在在 `stash@{0}`（`t6 debug configs`）里，不在工作区。开工前先确认 `git status` 干净、`git log -1` 是 `31678e9` 或更新，不要把 stash 直接 pop 回来——里面是把配置改坏的那一版。

**判据**：

- `/imu/data` 有 publisher 且频率 ≥ 95 Hz。
- 静置三轴角速度绝对值 < 0.05 rad/s。
- 静置 `linear_acceleration.z` 落在 9.6–9.8（说明传感器本身在工作）。

**已知现象与当前判读（2026-11-16 按 `logs/` 复核后更正）**：静置时 `angular_velocity.x` 的量值约 1.60 rad/s，而同轴 `/odom` 只有 −0.0006、`r_x` 全程 ±0.0001。静止刚体不可能有 1.6 rad/s，因此这是假值。

上一版写的"**恒** −1.59（≈ −π/2）"有两处不准，会把排查带偏：

**一、不是"恒负"，符号每次启动翻一次。** 把五次单帧抓取并排（前三次在 `logs/t6_*_once.txt`，后两次在 `logs/t6_ign_imu.txt` 与 `logs/t6_ros_imu_full.txt`）：

| 记录 | ω_x | ω_y | ω_z | a_x | a_y | a_z |
|---|---|---|---|---|---|---|
| 11-15 21:15 | **−1.6042** | −0.0248 | +0.0248 | 1.4565 | **−2.1970** | 9.7955 |
| 11-15 21:16 | **−1.5846** | −0.0396 | +0.0407 | 1.4280 | **−2.2206** | 9.8237 |
| 11-15 21:27 | **−1.5984** | −0.0355 | +0.0368 | 1.4050 | **−2.2284** | 9.8155 |
| 11-16 13:21（gz 侧） | **+1.5993** | +0.0070 | −0.0186 | 1.3730 | **+2.2187** | 9.6084 |
| 11-16 13:22（ROS 侧） | **+1.6001** | +0.0278 | −0.0218 | 1.3731 | **+2.2113** | 9.6103 |

`ω_x`、`ω_y`、`ω_z`、`a_y` **四个量整组同时翻转**，`a_x`、`a_z` 不翻。幅值跨两天五次稳定在 1.600（样本标准差 0.008），符号按启动次随机。

两条推论:
- `ω_y`/`ω_z` 不是独立噪声——独立噪声不会跟着 `ω_x` 的符号走。它们是同一个伪量的小分量。所以判据"静置三轴 < 0.05 rad/s"现在三轴一起不过，不是只有 x 轴坏。
- `a_x`、`a_z` 是干净的：按 pitch −8.1° 算静态比力应为 (1.383, 0, 9.712)，实测 x 落在 1.373~1.457、z 落在 9.608~9.824，都对得上。**`a_y` 的 ±2.22 是凭空多出来的**，且与 `ω_x` 同生同灭。所以这是一个**同时污染 x 转动通道与 y 加速通道的伪量**，不是单纯的陀螺故障。

**二、`≈ −π/2` 是巧合，不要顺着它去猜 90° 装配错误。** 十个样本的 |ω_x| 均值 1.6002、标准差 0.008，而 π/2 = 1.5708，差 0.029 ≈ 3.6σ。帧间抖动只有 ±0.01，所以这个差是显著的，不是 π/2。

**三、同一条消息自己就是矛盾的，这一条最关键。** `logs/t6_ign_imu.txt` 是绕过 bridge 的 gz 原始话题，相邻两帧（Δt = 0.01 s）：

```
seq: 668   orientation { x: 0.0012103  y: -0.0704977  z: 0.0164295  w: 0.9973759 }
           angular_velocity { x: 1.5993  y: 0.0070  z: -0.0186 }
seq: 669   orientation { x: 0.0012130  y: -0.0705243  z: 0.0164612  w: 0.9973735 }
           angular_velocity { x: 1.6161  y: -0.0021  z: -0.0329 }
```

把 `orientation` 求导，roll 变化率约 5×10⁻⁵ rad/s；同一条消息的 `angular_velocity.x` 报 1.6 rad/s，**差 4 个数量级**。这同时排除两件事：

- **排除坐标约定**。约定错只会把分量换轴或换号，不会让同一条消息里两个字段互斥。
- **排除"传感器没被更新、读的是未初始化常数"**。`orientation` 是活的且正确（y 分量 −0.0705 对应 pitch −8.1°，与 `/odom` 一致），`seq` 从 668 连续递增到 760 不掉帧。`ImuSensor::Update()` 在跑。

已排除的（沿用上一版，仍成立）：桥接（gz 原始话题与 ROS 侧同一时刻数值一致）、噪声（σ 0.01 造不出 1.6；另外 `logs/t6_no_noise_once.txt` 去噪后 ω_y/ω_z 仍是 ±0.035，与带噪时同量级，说明那点抖动本来就不是高斯噪声）、姿态安装（orientation 换算得 roll 0.0058° / pitch −8.11° / yaw 2.33°，与静态配平角一致）。

**补一条排除项**：`Sensors` system 的缺失**不是**原因。Fortress 里 `Imu` 是自含 system——自己创建并持有 `ImuSensor`、自己在 PostUpdate 里喂数据、自己调 `Update()` 发布；`Sensors` 只驱动 camera / gpu_lidar 这类**渲染**传感器。所以 step1 把 `Imu` 换成 `Sensors` 得到 `imu_samples=0`，原因是没有任何 ImuSensor 被创建，不是"传感器拿不到物理数据源"。本卡第 1 条改动（两个 system 并存）是**为 T8 的 gpu_lidar 准备的，与本故障无关**，不要把它当成修复手段。

**幅值稳定 + 符号随启动翻 + 只污染 x 转动与 y 加速**，指向求解器层面的病态约束，而不是传感器配置。模型里正好有 9 个近奇异刚体：`buoyancy_link`（m=0.01，I=1e−6）和 8 个螺旋桨（m=1e−5，I=1e−9，revolute + damping 0.001）。xacro 第 97 行和 137–142 行的注释已经两次记录过同类病态（ill-conditioned fixed-joint solve、附加质量取大时发散成 NaN 并触发 AABB 检查 abort），这是第三次。

**对照实验（分两步，一次只动一件事）**：

步骤 A：**动态**单 link 对照。新增一个最小模型：单 link、`mass` 12、惯量取与本体同量级、挂一个参数与 auv 完全一致的 imu sensor，**不要**推进器、不要浮力、不要水动力，放进 `auv_underwater` 静置 10 s。

> 注意：**不能用 `static` 模型**。`static` 的刚体不参与物理求解，它的角速度必然是 0，无论真实原因是什么都会"正常"，这个对照学不到东西。必须是动态刚体（可以让它停在水面以上靠重力落在一个 box 地面上，或干脆给它一个远离 auv 的位置自由下落 10 s——关键是它在求解器里）。

- box 正常（三轴 < 0.05）→ 故障来自本模型的近奇异刚体，进步骤 B；
- box 也报 ±1.6 → 与 AUV 模型无关，是 Fortress 的 Imu system 或该版本的已知问题，**停下写结论**，不要继续改模型。

步骤 B（只在步骤 A 指向模型时做）：二分，两个候选各试一次，一次只动一个。

- (a) 注释掉 8 个推进器实例化（连 revolute joint 和 Thruster 插件一起），保留浮力；
- (b) 保留推进器，把 `joint_buoyancy` 的 `preserveFixedJoint` 去掉，或把 `buoyancy_link` 的 mass/inertia 抬两个数量级。

哪一个让 ω_x 归零就是它。**这一步是诊断不是修复**：结论出来后怎么改要回到 §1.5 第 1 条（不改物理参数）下面单独议，不许顺手改完就提交。

`[VERIFY]`：结论由人看完数据拍板。没有步骤 A 的结果之前，不许继续调传感器参数。

**产出**：`docs/week8/imu_gyro_fault.md`——上面那张五次符号翻转表、orientation 求导与 angular_velocity 互斥的那两帧原文、步骤 A/B 的结论。

---

### T7 加深度计（用带噪真值模拟，不用 air_pressure）

**目的**：控制器不再依赖 `/odom` 的真值 z；论文写着有压力深度计，代码里必须有一个同口径的输入。

**先给结论：`air_pressure` 这条路物理上不成立，别走。**

Fortress 没有 `type="depth"`。`air_pressure` 插件机器上有，Humble 的 bridge 也支持 `FluidPressure`，但 gz 的 AirPressureSensor 算的是**标准大气随高度**的压强，约 0.12 hPa/m；水下静压约 98 hPa/m。拿 `z = p/(ρg)` 配 ρ=1000 去折算，量级会错约 800 倍。

`altimeter` 看着像出路，但 Humble 的 `ros_gz_bridge` 的 convert 里没有 Altimeter（只有 BatteryState / CameraInfo / FluidPressure / Image / IMU / Joy / LaserScan / Magnetometer / NavSat / PointCloudPacked）。

所以本卡改成**用 `/odom` 的 z 叠噪声与偏置，按压力深度计的口径发布**，论文里诚实写"以带噪真值模拟压力深度计"。这是仿真里的常规做法，比用一个模型不对的传感器诚实。

**改动**：

1. 新增 `auv_control/scripts/depth_sensor_sim.py`：订阅 `/odom`，取 `pose.position.z`，叠加白噪声 σ_z（默认 0.01 m）、常值偏置 b_z（默认 0），再用一阶低通模拟传感器带宽（默认 5 Hz）。
2. 发布 `/depth_sensor`（`sensor_msgs/msg/FluidPressure`），按 `p = p_atm + ρ g (z_surface − z)` 换算，让下游看到的是真实口径而不是裸 z。
3. 控制器增加 `depth_source` 参数：`odom` / `sensor`，默认 `sensor`。

`[TODO]`：σ_z、b_z、带宽，以及控制器从 FluidPressure 反解 z 的基准面由人定，写进参数文件。

**验收**：

```bash
ros2 topic echo /depth_sensor --once
# 三个站位分别读数
ros2 launch ... spawn_z:=-2.0    # 读一次
ros2 launch ... spawn_z:=-3.0    # 读一次
ros2 launch ... spawn_z:=-4.0    # 读一次
```

**判据**：

- 三档读数随设定深度单调变化，与 `spawn_z` 偏差 < 0.05 m；
- 静止时抖动标准差 < 0.02 m（σ_z 0.01 经 5 Hz 低通后应更小）；
- 把 σ 置 0 时读数等于精确 z，用来验证换算链路本身没错。

**不做**：不引用 `air_pressure`；论文里不写"物理压力计"，只写在仿真里用带噪真值模拟。

**实现与验收记录（2026-11-21）**：新增 `depth_sensor_sim.py`，默认 σ=0.01 m、偏置 0、带宽 5 Hz；控制器默认通过 `/depth_sensor` 反算 z，`depth_source=odom` 可切回真值。一次性脚本 `ros2 run auv_control measure_depth_sensor` 串行执行三站位、零噪声和闭环噪声窗口，原始数据在 `logs/t7_depth_sensor/`。三站位反算误差最大值分别为 0.01135、0.01133、0.01135 m，均小于 0.05 m，均值随 -2/-3/-4 m 单调变化。零噪声首帧与 odom z 相同到浮点精度；后续有运动时一阶低通会产生预期滞后，不能把运动中的输出要求为瞬时等于真值。闭环噪声窗口 401 帧，`sensor_z - odom_z` 标准差 0.00584 m，小于 0.02 m；传感器 z 自身标准差 0.186 m，包含艇体实际运动，故不作为静态噪声指标。该窗口平均垂向速度 0.0762 m/s，并非静态测量。传感器误差、站位精度和压力换算链路通过；“静止时绝对输出抖动”未单独测量，参数仍是仿真设定而非厂家标定值。

---

### T8 加水平面 360° 测距

**目的**：二维避障的唯一感知输入。必须是**水平面单层**扫描，不要 3D 点云。

**改动**：

1. `auv.xacro` 加 `type="gpu_lidar"`，`<horizontal><samples>360</samples><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>`，垂直方向只留 1 线（`<vertical><samples>1</samples>`），量程 `min 0.2 / max 10.0`，`update_rate` 10。SDF 里的角度要写数值，`-π` 这种符号解析不了；另外 `[−π, π]` 上取 360 个采样首尾会重复，要 360 条互异射线应把 `max_angle` 取到 `π − 2π/360`。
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

**风险（必须在本卡验，别留到 T18）**：`gpu_lidar` 走 ogre2 渲染，`headless:=true` 时需要 EGL/GPU 上下文。没有可用 GPU 时 `/scan` 会是空的，而仿真本身不报错。先跑一次 headless 确认有数据，再谈后面的跑批。

**实现与验收记录（2026-11-21）**：`base_link` 增加 `gpu_lidar`，安装位姿 `(0.22, 0, 0.13) m`；z 高于 0.12 m 本体碰撞半径，避免空场中雷达扫到自身。水平角 -π 至 `π-2π/360`，360 个不同方向，垂直 1 线，量程 0.2–10 m、10 Hz。`/scan` 经 `ignition.msgs.LaserScan` 桥接。脚本 `ros2 run auv_control measure_horizontal_lidar` 在同一 headless 仿真先测空场，再生成 0.3 m 直径静态圆柱复测；原始扫描和启动日志在 `logs/t8_horizontal_lidar/`。空场 20 帧均为 360 ranges、仿真时间频率 10.0 Hz、360 条均为 `inf`（中位数 `inf`）。障碍场 20 帧同为 360 点和 10.0 Hz，正前方读数 1.0127 m，相对 1.0 m 误差 0.0127 m。测试圆柱高度为 8 m，以覆盖模型约 0.29 m/s 的上浮；直径及水平测距条件符合判据。headless 下 GPU 渲染与 `/scan` 均正常，T8 验收通过。

---

## 6 阶段 D：整定

### T9 阶跃测试记录器 [v1 已 commit b76bb6a 验收 fe9ea12，v2 未开始]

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

**实现与验收记录（2026-11-21）**：`step_logger --axis yaw --amp 0.3` 在仿真时间 2 s 通过控制器参数服务更新 `desired_yaw`，同时保存固定 13 列诊断 CSV 与 `/odom` 辅助 CSV。`measure_t9v2` 串行启动 headless 仿真并完成一次 8 s yaw 阶跃：401 行诊断数据，记录至 8.004 s；目标均值从 0.0 到 0.3 rad，阶跃差 0.300 rad；`actual_dt` 全程 0.020 s；`tau_z_applied` 范围 -0.00539 至 0.24878 N·m。控制器确认接受 `desired_yaw=0.300000`；所有 13 列数据有限，行数、目标幅值、dt 判据通过。CSV 与 summary 在 `logs/t9v2_yaw/`。T10 只采当前 PID 配置的逐轴阶跃响应，不自行选择或修改增益。

---

### T10 按轴整定，顺序固定 depth → roll/pitch → yaw

**目的**：把四个通道从"模型算的临时值"变成"有响应数据支撑的值"。

**改动**：只改 `controller.yaml`，每次一个轴，记录改动前后对比。

**pitch 这一轴有结构性问题，先处理再整定**：静态配平需要 0.342 N·m 的持续力矩（推导见 §2.2）。当前 `kp = 1.00, ki = 0`，纯 P 的稳态误差 = 0.342 / (1.00 + 2.349) ≈ 0.102 rad = **5.85°**，离 1° 门槛差得远；要纯 P 达标得把 `kp` 提到 17.3 以上，那会把带宽推到噪声上。所以 pitch 必须加 `ki`，让积分项吃掉这个常值偏置。

`out_max: 6.0` 是够的：垂四推能给出的 `τ_y` 上限约 7.0 N·m（T3/T4 在 x=0.08、T5/T6 在 x=−0.13，各 16.7 N），6.0 留了余量。

roll 不受影响——推进器在 y 方向对称，浮心 y 与重心 y 都是 0，没有静态横滚力矩。depth 也没问题，`ki 0.5` 已经在，`kp 13.2 / kd 23.76` 对应 ζ≈0.9、ts≈4.4 s。

`[TODO]`：新增益由人根据 T9 的 CSV 定，Codex 不自己选。pitch 的 `ki` 初值建议 0.05，与 yaw 同量级。

**判据**（判定门槛，第一轮按此判，之后按实际调整并写进 commit）：

| 通道 | 稳态误差 | 超调 | 调节时间 |
|---|---|---|---|
| depth | < 0.05 m | < 10% | < 8 s |
| roll | < 1° | < 15% | < 6 s |
| pitch | < 1° | < 15% | < 6 s |
| yaw | < 2° | < 20% | < 8 s |

**额外判据**：`saturation_scale` 在全程 ≥ 0.9（若长期饱和，说明增益或限幅不合理，回去改 T10 而不是硬凑指标）。

**产出**：`docs/week8/pid_tuning_table.md`，四个通道各一张表：初值、终值、稳态误差、超调、调节时间、对应 CSV 路径。

**当前进度（2026-11-21）**：按用户要求未改 `controller.yaml` 增益，只测现有参数的基线响应。脚本依次独立启动四次 headless 仿真，`spawn_z=-40`，阶跃分别为 depth +0.2 m、roll/pitch/yaw +0.1 rad；每次在仿真时间 5 s 改目标并记录至 12 s，四次均收到控制器参数服务的成功确认，各有 601 个样本。depth 初/末均值 -39.9944/-39.7731 m，末误差 +0.0269 m，峰值响应 0.2227 m；roll 初/末均值 0.0000002/0.01779 rad，末误差 -0.08221 rad；pitch -0.10039/-0.07062 rad（含初始配平），末误差 -0.17062 rad；yaw -0.000043/0.10672 rad，末误差 +0.00672 rad、峰值超调 0.00709 rad。各次 z 范围均约 -40 至 -39.77 m，全程满足深水范围。原始 CSV 与 summary 在 `logs/t10_responses/`。本轮仅提供未整定基线，不能声称 GATE-1 通过。

`[GATE-1]`：四行全部达标才进阶段 E。

---

### T10c 速度与转向闭环（阶段 E 的硬前提）

**目的**：现在 `on_cmd_vel` 只读 `linear.x / linear.y`，各自乘 `surge_gain = 50`、`sway_gain = 50` 直接当力发出去；`angular.z` **完全没被读取**。也就是说 `/cmd_vel` 目前是一条开环力指令：稳态下力与速度是平方根关系（`F ≈ k v²`），策略输出的 0.56 m/s 对应不到一个确定的力，而且五个策略都没法转向。T11 契约里的 `(vx, vy, wz)` 在当前控制器上落不了地。

**改动**（只动控制器与配置，不动 URDF）：

1. surge / sway 改成速度闭环：`error = v_cmd − v_meas`，`v_meas` 取 `/odom` 的 `twist.linear.x/y`（机体系，T2 已确认），PID 输出映射到 `force.x/y`。前馈项用 `F ≈ k_f v + k_q v|v|`，`k_f`、`k_q` 由水动力系数 `xDotU = −1.2`、`xUabsU = −15.3` 反推。
2. yaw rate 模式：读 `angular.z`，与 `r_z` 做 PI，输出 `torque.z`；现有 yaw 角度律保留，用参数 `yaw_mode: angle | rate` 切换。
3. 两者都走 `controller.yaml`，不许写死。
4. 新增 `v_max` 参数，超限钳位并置饱和标志（阈值由 T11 定）。

`[TODO]`：`k_f`、`k_q`、速度环 PID、`yaw_mode` 默认值由人定。

**验收**：`/cmd_vel` 给阶跃 `vx = 0.3`，记录 `v_meas` 稳定值；给 `wz = 0.3`，记录 `r_z` 稳定值。

**判据**：

- `vx` 稳态误差 < 0.05 m/s、调节时间 < 8 s；
- `wz` 稳态误差 < 0.05 rad/s；
- 指令置 0 后 `v_meas` 收敛到 0，不是继续漂；
- `saturation_scale` 全程 ≥ 0.9。

**为什么必须排在 T11 之前**：T12–T14 的验收写成"到达目标 1 m 内""碰撞率为 0"，这些只有在速度可控时才成立。跳过这一环直接做避障，测出来的是"策略输出了但机器没照做"，不是方法之间的差异。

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

**五配置定义（B1–B5，T18 依赖这张表）**

| 配置 | 名称 | 构成 | 与上一档的差别 |
|---|---|---|---|
| B1 | 朴素 APF | 固定阈值斥力 + 引力 | 基线 |
| B2 | APF + 动态接近项 | B1 + 沿视线的接近速度 `v_r·u_los` 进斥力 | 只多这一项 |
| B3 | 改进 APF | B2 + GNRON（目标附近斥力按 `distance_to_goal` 缩放） | 只多 GNRON |
| B4 | VO | 速度障碍锥 + 锥外最近可行速度 | 换方法，不是 APF 的叠加 |
| B5 | 风险门控 | B3 与 B4 按 `R(t)` 切换 + 云端降频 | 多一层调度 |

B2 此前没有定义（T12–T15 只写了 B1/B3/B4/B5，而 T18 的判据里出现了 B2−B1）。现在按上表定死：B2 = B1 加接近速度项，B3 = B2 加 GNRON。这样 B2−B1 只差一项、B3−B2 只差一项，消融是干净的。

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

**前置**：T10c 必须先完成。当前 `/cmd_vel` 还是开环力指令，`angular.z` 没被读取，策略输出的 `wz` 无处可去。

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

### T12b APF 加动态接近项（B2）

**目的**：B1 只看距离，看不到相对速度，对迎面来的障碍反应慢一拍。这一档只补这一项。

**改动**：在 `NaiveApf` 基础上加沿视线的接近速度项：`v_r·u_los` 计入斥力，迎面时提前加大、远离时减弱。

`[TODO]`：该权重由人定。

**验收**：同 T12 场景。

**判据**：B2 的 `d_min` 不低于 B1；窄通道场景下停滞点比 B1 更靠后或能通过。其余表现应与 B1 接近——若 B2 明显改变了静态场景的表现，说明这一项实现超范围了，回头查，别顺手把 GNRON 也加进去。

---

### T13 改进 APF（B3：只加 GNRON）

**目的**：修掉"目标躲在障碍阴影里时被斥力推开"这个经典失效。接近速度项已经在 T12b 做完，本卡只加 GNRON。

**改动**：在 B2 的实现上只加 GNRON：目标附近的斥力按 `distance_to_goal` 缩放。

`[TODO]`：缩放指数由人定。

**验收**：同 T12 场景（T10b 的 `auv_scene_obstacle`），另加 T10b 的 `auv_scene_channel`。

**判据**：B3 与 B2 对比，`d_min` 不减、成功率不低于 B2；窄通道场景 B3 必须能通过而 B1/B2 不能——这是 GNRON 存在的理由，做不到说明实现不对。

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

**R 与 σ 是循环依赖，实现里必须定死**：R 含 `[|e| − σ]+`，而 σ 又含 R。统一规定**用上一拍的 R 计算本拍的 σ**，上一拍不存在时 R 取 0。不写这一条，每个人写出来的都不一样，实现时还会卡住。
3. `N_switch` 在 `/avoidance_state` 里累计。

`[TODO]`：`w_d, w_v, w_e, R_hi, R_lo, R_cloud, tau_dwell, κ, σ0, γ` 全部由人定。这些是论文里的参数表，必须人定后写进论文 Section IV。

**验收**（不需要真实避障，先验门控逻辑）：

```bash
# 写成 ament_add_gtest 目标，不是 ros2 run 的裸可执行
colcon test --packages-select auv_control --ctest-args -R risk_gate
```

`CMakeLists.txt` 里加 `ament_add_gtest(test_risk_gate test/test_risk_gate.cpp)` 并配好 `ament_target_dependencies`。现在 `CMakeLists.txt` 一个测试目标都没有，也没有 `ament_lint_auto`，要一并补上。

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

十个量的定义写进脚本头部注释，与论文 Section V.A 逐字对应。`E = Σ f_i² Δt` 取 `thruster_i/thrust`，但这个话题是分配器发出去的、在 Thruster 插件 `max_thrust_cmd` 钳位之前，**它本身就是指令值**，仿真里没有施加后的推力回读。所以指标命名为 `E_cmd`，论文里也写 `E_cmd`，不要写"实际推力"。若要发钳位后的量，需要改插件侧，本单不做。

`[TODO]`：`N_cloud` 在还没有 LLM bridge 时先由 `/cloud_admit` 的上升沿计数代替，T19 接上后改为真实请求数，换的时候不要改列名。

**验收**：单次运行产出 1 行 CSV + 1 份轨迹 CSV。

**判据**：每个指标都有非 NaN 值；`L` 与轨迹积分一致（误差 < 2%）；`E` 在悬停时为正值（推进器在抵消浮力）。

---

### T18 B1-B5 全矩阵跑批

**目的**：把 Table I 填满。

**改动**：新增 `scripts/run_matrix.sh`，循环 5 配置 × 4 场景 × N 重复，落盘 `results/matrix_YYYYMMDD.csv`。

**重复次数与随机源（2026-11-16 定稿）**：仿真本身是确定性的，跑 5 次只会得到 5 份相同数据。所以采用**注入小扰动**，让重复真正有意义：

1. 每次运行扰动初始位姿：位置 ±0.1 m（x/y/z 独立均匀）、姿态 ±2°（roll/pitch/yaw 独立）。
2. 噪声种子按 `run_index` 派生：`seed = base_seed ^ (run_index × 0x9E3779B1)`，每个（配置，场景，run）唯一。**禁止用同一组固定种子跑 5 次**，那样等于没扰动。
3. IMU 噪声必须真的开着（σ 0.01，见 T6b）。噪声关掉时扰动只剩初始位姿，5 次之间的差异会退化成"轨迹形状相同、起点不同"，方差会偏小——这一点要在论文里写清，不能拿偏小的方差当结论。

重复次数固定 5。抖动范围与种子派生规则同时写进 `scenario_table.md`，跑批脚本从那里读，不许在两处各写一份。

`[TODO]`：`base_seed` 的取值由人定，写进 `run_matrix.sh` 的参数，不要硬编码在循环里。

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
# 控制器冒烟：大部分卡改的都是控制器，只跑 false 挡不住回归
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-3.0 enable_controller:=true headless:=true
```

前三条能正常起、无报错、无 NaN 警告，第四条能起且 `/cmd_wrench` 有输出，才算可提交。

### 10.2b 两个会话并行时的分工（2026-11-16 新增）

T2 与 T6b 可以并行，但它们**共用一个工作区和一条 `main`**，不加约束会互相覆盖。规矩：

| | T2 | T6b |
|---|---|---|
| 可以改 | `scripts/imu_odom_compare.py`、`docs/week8/odom_frame_finding.md` | `urdf/auv.xacro`、`worlds/*.sdf`、`docs/week8/imu_gyro_fault.md` |
| 禁止碰 | 任何 `auv_description` 下的文件 | `scripts/imu_odom_compare.py` |
| 日志落盘 | `logs/t2_*` | `logs/t6b_*` |

两条额外规矩：

1. **`imu_odom_compare.py` 归 T2 独占。** T6b 验收静置角速度时**不要**用这个脚本（它正在被 T2 改),用 `ros2 topic echo /imu/data --once` 或 `ros2 topic hz` 就够——T6b 的判据只要频率、三轴量级、`a_z` 区间，不需要配对 CSV。
2. **谁先提交谁先 push，后提交的先 `git pull --rebase` 再 push。** 两张卡的改动集不相交，rebase 不会冲突。**不许用 `git push --force`**。

同时跑仿真:**可以两套并行**，做法见 `docs/week8/并行仿真环境隔离.md`。要点是每个终端都 export 配对的 `IGN_PARTITION` 与 `ROS_DOMAIN_ID`、两套都加 `headless:=true`。

> **变量名是 `IGN_PARTITION`，不是 `GZ_PARTITION`**。Fortress 的 ign-transport11 只读 `IGN_` 前缀，`GZ_` 是 Garden 之后才有的别名。写错**不报错也不警告**，但分区不生效、两套仿真的 Gazebo 话题仍然互串。和 §1.1 的 `ign` / `gz` CLI 前缀是同一类坑。

仍然不能并行的三件事：

1. **`colcon build`**——两套跑同一个 `install/`，重编译会替换正在被另一边使用的文件。build 前在对话里说一声。
2. **同一个文件的改动**——见上面的归属表。
3. **`git push`**——后提交的先 `pull --rebase`。

清理进程**不要用 `pkill -f "ign gazebo"`**。模式匹配不认分区（`IGN_PARTITION` 不出现在命令行里），会把另一套一起杀掉——这已经实测发生过一次。用对应终端的 Ctrl-C，或起的时候记下 PID 再 `kill -INT -$PID`。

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
| IMU 伪量定位结论 | `docs/week8/imu_gyro_fault.md` | T6b |
| 诊断 topic 字段定义 | `docs/week8/controller_state_layout.md` | T5 |
| PID 整定表 | `docs/week8/pid_tuning_table.md` | T10 |
| 场景参数表 | `docs/week8/scenario_table.md` | T16 |
| 指标定义与结果矩阵 | `results/matrix_<日期>.csv` | T17 T18 |
| 每周工作汇报 | `docs/week8/第八周工作汇报.md` | 阶段结束 |

---

## 12 一页速查：先做哪个

如果只有一天时间，按这个顺序：

1. **T2 frame 判定**——现在它排第一。已改为用 `/odom` 四元数自洽判定，**不依赖任何传感器**，所以不受 IMU 伪量影响，可以立刻做。它卡着 T4 的"要不要加坐标变换"，是阶段 B 的入口。注意激励要给到 `τ_z = 2.0`，0.3 的区分度不够。
2. **T6b 步骤 1（恢复配置）+ 步骤 A（动态单 link 对照）**——配置恢复是分钟级的活；对照实验决定伪量是模型问题还是 Fortress 问题。**对照必须用动态刚体，不能用 `static`**（static 不参与求解，必然读到 0，学不到东西）。
3. **T3 分配器分组缩放**——水平组（1,2,7,8）与垂推组（3,4,5,6）近乎解耦，分两组各算 scale 比全局加权干净。这条能解释掉"力矩掉了角速度还在"。
4. **T10c 速度与转向环**——不做这一环，阶段 E 五个策略既没法转向，也没法按速度验收。
5. **T10 给 pitch 加 ki**——静态配平要 0.342 N·m，`kp=1.0 / ki=0` 下稳态误差 5.85°，而门槛是 1°。纯 P 要达标得 `kp > 17`，加 ki 更合理。

已 commit 的不用再排：T0（`67a05ad`）、T9v1（`b76bb6a`，验收 `fe9ea12`）。

T1 先量 RTF 再决定要不要做（RTF 若本来就贴 1.0，它是预防性修复）。T7/T8（深度计、测距）是论文口径的前提，T10b 之后才是避障。**不要跳过 GATE-1 直接做避障**——控制环不稳时做的避障实验，测出来的是控制缺陷，不是方法差异。
