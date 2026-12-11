### T8 加水平面 360° 测距

**目的**：二维避障的唯一感知输入。必须是**水平面单层**扫描，不要 3D 点云。

**改动**：

1. `auv.xacro` 加 `type="gpu_lidar"`，`<horizontal><samples>360</samples><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>`，垂直方向只留 1 线（`<vertical><samples>1</samples>`），量程 `min 0.2 / max 10.0`，`update_rate` 10。SDF 里的角度要写数值，`-π` 这种符号解析不了；另外 `[−π, π]` 上取 360 个采样首尾会重复，要 360 条互异射线应把 `max_angle` 取到 `π − 2π/360`。
2. 桥接 `ignition.msgs.LaserScan ↔ sensor_msgs/msg/LaserScan`。
3. 传感器装在 `base_link` 的 x 前向、z 略高于中心处，位置写进注释。

`[TODO]`：量程与安装位置由人定。

**声呐近似的口径（2026-11-24 确认）**：真机装的是**扫描成像声呐**（Ping360 类，
单平面 360° 机械扫描，波束约 2°(水平) × 25°(垂直)，最大量程 50 m，一圈若干秒；
软件 Ping Viewer，文档 `docs.bluerobotics.com/ping-viewer/`）。
所以仿真用单层 360° `gpu_lidar` 近似它是**物理上站得住**的 —— 两者都是单平面扫描，
论文可以直接写"扫描声呐"，不必自称"用激光冒充声呐"。需要注明的是仿真做了两处理想化：
扫描速率（仿真 10 Hz 整帧 vs 真机数秒一圈）和垂直波束宽（仿真 0° vs 真机约 25°）。
后者的方向是偏保守的：真机 25° 垂直开角对俯仰倾斜比仿真更宽容，
仿真里 scan plane 倾斜就丢目标，真机不会那么脆。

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

### T7b 伪 DVL 与伪 UGPS [已作废 2026-12-11]

**作废理由**（不是"来不及做"，是口径不需要）：四篇参考论文的状态反馈全部取自仿真器真值，只建模感知通道——参考1 MATLAB 理想量测；参考2 Gazebo `state pool`；参考3 / Wang IoTJ 2026 明写 UUV Simulator "provides the AUV dynamics and vehicle states, including position, velocity, attitude, and angular velocity"，且只建模成像声呐（30 m、120° 视场），其 HIL 实验也是 "state feedback from Gazebo"。本项目的论文主张是门控如何分配云预算，不是速度环鲁棒性，照此口径即可。

替代做法（已写入 `docs/改卡清单_2026-12-09.md` §7.2）：

1. 论文里加一句"state feedback is taken from the simulator; obstacle perception is modelled on the sonar channel; velocity sensing is hardware-available but not closed in simulation"。
2. 抗噪实验改为**扰动门控输入**：`noise_gate_pct` 给 `d_min` 与 `v_r` 各加相对噪声，P3 稀疏场景 5 次，看 `N_cloud` 与 `SR` 是否漂移。不碰 PID 增益，不进 510 矩阵。
3. `velocity_source` 参数**不存在**，不要加；T11 的 `v_meas` 永远取 `/odom`。

以下原卡内容仅作存档，**不要再实现**。`scripts/` 下没有 `dvl_sensor_sim.py`、`ugps_sensor_sim.py`，也不要新建。

---

**原目的**：把真机的两个量测通道在仿真里补齐。真机装有 Water Linked DVL（`192.168.2.95`，
输出机体系 u/v/w）与 UGPS（`192.168.2.94`，输出全局 x/y），但仿真里现在没有对应物。

**改动**（口径完全照抄 T7，不要另立一套）：

1. 新增 `auv_control/scripts/dvl_sensor_sim.py`：订 `/odom`，取 `twist.linear.x/y/z`（机体系，T2 已确认），
   加白噪声 σ_v + 常值偏置 b_v + 一阶低通，发布到 `/dvl/velocity`。
2. 新增 `auv_control/scripts/ugps_sensor_sim.py`：订 `/odom`，取 `pose.position.x/y`，
   加白噪声 σ_p + 一阶低通，按 UGPS 的低更新率发布到 `/ugps/position`。
3. 控制器增加 `velocity_source: dvl | odom` 参数，默认 `dvl`，`odom` 退回真值——
   与 T7 的 `depth_source` 同一套逃生口，排障时能一键回真值。
4. 噪声参数全部走 `controller.yaml` 或节点参数，不许写死。

`[TODO]`：σ_v、b_v、DVL 带宽与发布率、σ_p、UGPS 发布率由人定。取值优先按
`docs.waterlinked.com` 上的器件指标填，填不到的标注为"本文设定"，**不要**假称是厂家标定值——
这一点与 T7 记录里那句"参数是仿真设定，不是厂家标定"一致。

**验收**（照 T7 的两段式）：

1. σ 置 0 时，`/dvl/velocity` 与 `/odom` 的 `twist.linear` 逐帧相等到浮点精度；
   `/ugps/position` 与 `/odom` 的 `pose.position.x/y` 同理。
2. 噪声开启、闭环运行一段窗口，统计 `sensor − odom` 的差值标准差。

**判据**：

- σ=0 时两路输出与真值一致（浮点精度）；
- `dvl_v − odom_v` 的标准差 < 2σ_v，`ugps_p − odom_p` 的标准差 < 2σ_p；
- ~~`velocity_source` 从 `odom` 切到 `dvl` 后，T10c 的四条判据仍然全部满足~~ **此条随本卡作废，不执行**。

**完成后要改的地方**：~~T11 契约里 `v_meas` 改为 `/dvl/velocity`；T18 噪声清单加 σ_v、σ_p~~ **不执行**。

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
| roll | **阶跃口径作废，见下方「roll 判据改调节口径」** | — | — |
| pitch | < 1° | < 15% | < 6 s |
| yaw | < 2° | < 20% | < 8 s |

**额外判据**：`saturation_scale` 在全程 ≥ 0.9（若长期饱和，说明增益或限幅不合理，回去改 T10 而不是硬凑指标）。

#### roll 判据改调节口径（2026-12-02）

**原阶跃判据作废。** 原判据用 `+0.1 rad` 阶跃测「稳态误差 < 1°」，但 roll 轴有被动浮力
刚度 `K = B·BG = 120.0744 × 0.02 = 2.4015 N·m/rad`，**且没有持续力矩**（推进器 y 向
对称，浮心 y = 重心 y = 0）。该判据等于要求控制器对抗浮力扶正、稳定停在 5.7° 偏角——
这不是 roll 控制器的任务，而且达标需 `kp ≥ 11.4`，会把闭环 `ωn` 推到 1.41 Hz，
是被动模态 0.5889 Hz 的 2.4 倍，正是 T10d 判定「roll 控制器是病根」的机制。

`logs/t10_responses_round4/roll/` 实测稳态 `-4.006°`，与纯 P `kp=1.00` 的理论值
`ref·kp/(kp+K) ⇒ +4.045°` 吻合到 1%。**这是确定性物理偏置，不是整定不良。**

roll 控制器的任务是**提供阻尼**，扶正由被动刚度负责。新判据测衰减：
`desired_roll = 0` 全程不变，给 10° 初始扰动后放开（幅度与 T0c 自由衰减实验同量级，
那次测得 `f = 0.5889 Hz`、对数衰减率 `0.195/cycle`，可直接对照）。

| 项 | 门槛 |
|---|---|
| 1. 残差 | 扰动后 5 s 内 `\|φ\| < 1°`，之后保持 |
| 2. 衰减 | `10° → 1°` 用时 < 3 s |
| 3. 阻尼 | 对数衰减率 ≥ 1.0/cycle，或过阻尼无振荡 |
| 4. 不加刚度 | 闭环 `ωn ≤ 1.3 × 0.5889 Hz = 0.766 Hz` |
| 5. 饱和 | `saturation_scale` 全程 ≥ 0.9 |

**频域口径补充（2026-12-04）**：`reports/freq_id.md` 的频域 PM/GM/穿越频率/延迟裕度于 2026-12-03 作废；原因是 D 项作用于滤波后的测量速率，`T_ry` 不是互补灵敏度，不能用 `T/(1-T)` 反演开环，详情见该报告的修正说明。判据 4 只需要闭环 `ωn`，不依赖上述作废的裕度结果。判据 4 应比较本判据自身衰减协议下、同方法/同幅值/同深度的被动基线（Phase 2 组 C），而不是 T0c 的 `0.5889 Hz` 峰值法基线。旧数值中 `0.824/0.5889 = 1.399`，而 `sqrt((K+Kp)/K)=sqrt(3.4015/2.4015)=1.190`；二者不相等，说明两者测量口径不一致，不能直接据此判定。

第 4 条防 `kp` 把模态推离被动频率，与 T10d 对齐；**它与 T10d 的横滚方案耦合**，
若 T10d 改横滚结构（如调 BG），本条数值要跟着动。
第 2 条的 3 s 与第 4 条的 1.3 倍是工程判断，无外部依据，可按实测调整。

`roll.ki` 保持 0：无持续力矩则无偏置可吃，`ki` 只加一个慢实极点
（`ki=1.5` 时主极点 `-0.487`，反而变慢）。

**pitch 相反，必须保留 `ki`**：pitch 有持续配平力矩 `0.342 N·m`
（`K·8.1° = 0.3395 N·m`，与登记值吻合），纯 P 达 1° 需 `kp ≥ 17.19`，
会把 `ωn` 从 0.402 Hz 推到 1.149 Hz（2.86 倍）。两轴结论相反，
根源是**有没有持续力矩**。

#### depth 调节时间的口径（2026-12-02）

`ts ≈ 4/(ζωn)` 只在 `ζ < 1` 时成立。depth 现增益 `ζ = 1.714` 是过阻尼，
极点 `-2.4622 / -0.2553`，慢极点主导 ⇒ 线性预测 `ts(2%) ≈ 15.67 s`。
但 `round4` 实测 `ts = 5.18 s`（PASS），快 3 倍——`zWabsW = -178.87` 的二次阻尼
在 0.2 m 阶跃的大信号段主导，等效阻尼远高于线性值 `31.067`。
**因此 depth 候选增益不能用线性二阶公式推，须从实测响应反算等效模型，
并标注该等效值的适用幅度范围。**

**产出**：`docs/week8/pid_tuning_table.md`，四个通道各一张表：初值、终值、稳态误差、超调、调节时间、对应 CSV 路径。

**当前进度（2026-12-02，新被控对象）**：T0c 换被控对象后七组增益全部作废，GATE-1 重挣中。`logs/t10_responses_round4/` 为未整定基线（四轴独立 Gazebo 进程，首帧 `sim_t < 2.0`，`saturation_scale` 全程 1.0）：depth 稳态 `0.00989 m` / 超调 `5.19%` / `ts 5.18 s` PASS；pitch 稳态 `0.00001°` / 超调 `0.0057%` / `ts 1.86 s` PASS；yaw 稳态 `0.136°` / 超调 `9.85%` / `ts 0.62 s` PASS；roll 按原阶跃判据 FAIL（稳态 `-4.006°`），该判据已作废，按上方调节口径重测。本轮未改任何增益。

**当前进度（2026-11-21）**：按用户要求未改 `controller.yaml` 增益，只测现有参数的基线响应。脚本依次独立启动四次 headless 仿真，`spawn_z=-40`，阶跃分别为 depth +0.2 m、roll/pitch/yaw +0.1 rad；每次在仿真时间 5 s 改目标并记录至 12 s，四次均收到控制器参数服务的成功确认，各有 601 个样本。depth 初/末均值 -39.9944/-39.7731 m，末误差 +0.0269 m，峰值响应 0.2227 m；roll 初/末均值 0.0000002/0.01779 rad，末误差 -0.08221 rad；pitch -0.10039/-0.07062 rad（含初始配平），末误差 -0.17062 rad；yaw -0.000043/0.10672 rad，末误差 +0.00672 rad、峰值超调 0.00709 rad。各次 z 范围均约 -40 至 -39.77 m，全程满足深水范围。原始 CSV 与 summary 在 `logs/t10_responses/`。本轮仅提供未整定基线，不能声称 GATE-1 通过。

`[GATE-1]`：四行全部达标才进阶段 E。

---
