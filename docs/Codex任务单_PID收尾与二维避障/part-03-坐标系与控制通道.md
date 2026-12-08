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
