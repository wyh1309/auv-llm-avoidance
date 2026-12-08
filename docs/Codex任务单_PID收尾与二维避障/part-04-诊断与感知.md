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
