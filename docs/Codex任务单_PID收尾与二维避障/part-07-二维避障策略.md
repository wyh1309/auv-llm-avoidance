## 7 阶段 E：二维避障

**统一接口契约**（T11 定死）：

- 节点名 `auv_local_avoider`，运行频率 10 Hz，部署在 `auv_control` 包。
- 订阅：`/odom`（pose+twist）、`/scan`（LaserScan）、`/goal_cmd_vel`（`geometry_msgs/Twist`，来自外层目标）。
- 发布：`/cmd_vel`（`geometry_msgs/Twist`，改写后的机体系速度指令）、`/avoidance_state`（`std_msgs/Float64MultiArray`）、`/cloud_admit`（`std_msgs/Bool`，按门控判决给客户端的放行标志）。
- `/avoidance_state` 字段固定（**2026-12-11 改，原 `mode`/`policy_id` 作废**）：

```text
[0] speed_tier (0=nominal, 1=slow)
[1] R(t)
[2] d_min
[3] cloud_admit 的当前值 (0/1)
[4] N_switch 累计档位切换次数
[5] d_front 前向 ±25° 扇区最小距离
```

- **避障层只输出机体系速度修正，不直接写力矩**。力矩由控制器负责。
- **只做水平面**：所有距离和视线向量取 x-y 投影，忽略 z。

**唯一的本地策略：L1（2026-12-11 定稿，B1–B5 阶梯作废）**

| 项 | 定义 |
|---|---|
| 名称 | L1 |
| 构成 | **纯斥力安全滤波器**：斥力 + 沿视线的接近速度项 + 转向规则。**没有引力项、没有 GNRON** |
| 输入 | `/goal_cmd_vel`（外层给的目标速度，机体系）、`/scan`、`/odom` |
| 运行 | 10 Hz，全程常开，任何 \(R\)、任何云端状态下都不关闭、不降频 |
| 地位 | 唯一的安全层；门控只调云预算和速度档，不调 L1 |

**为什么删掉引力与 GNRON（2026-12-11 定，Claude 提问后裁决）**：T11/T12 的合成式本来就只有"取小"没有"相加"（`v_par = min(v_goal_par, ...)`），引力项从未进入输出，是定义与实现不一致。GNRON 的唯一作用是修 APF 的目标附近局部极小，没有引力就没有局部极小，它也就没有作用对象。删掉这两项还连带解决三个问题：

- 不需要 `/goal_pose` 话题。仓库里没有任何 goal pose 发布者，为它新造一个话题等于为演示造基础设施，对论文没有增量。
- `distance_to_goal` 不再是依赖，T12 判据里"目标在障碍后方 3 m"改为"`/goal_cmd_vel` 指向障碍后方 3 m 的点"。
- 论文里不能再写"改进 APF"，改写"局部斥力安全滤波器"。这是论文侧的同步项，不是本单的活。

旧的 B1–B5 五档阶梯（含 B2 差分、B4 VO、B5 的"B3/B4 按 R 切换"）**整体作废**，不再作为消融维度，也不进论文 Table I。理由：论文的主张是"门控只分配云预算、不承担安全"，四策略可插拔是另一篇论文的贡献，放在这里既稀释主张又拉长实验。

`ApfPolicy` 内部的 `approach_term` 布尔开关保留（便于单点排障），但**实验矩阵只用开**，不设第二档。

### T10b 最小可用场景（阶段 E 的入口，必须先做）

**目的**：T12/T14 的验收都需要"单障碍"和"窄通道"两个场景。原先把场景放在 T16，会造成依赖倒置——策略还没法验，场景还没造。所以先做最小场景，四场景矩阵留到 T16 扩展。

**改动**：新增 `worlds/auv_scene_obstacle.sdf`（单静态圆柱，直径 0.3 m，位于 AUV 前向 1.5 m）与 `worlds/auv_scene_channel.sdf`（两侧平行墙，通道宽 1.2 m，长 6 m）。障碍是 `static` model，坐标写死在 SDF 注释里。

**水域边界的决定（2026-11-28 定稿，不要再反复）**：**仿真主线全程开阔水域**，
延续 `auv_underwater.sdf` 的无界域（水面 `z=+1.2 m`、无底无墙），阶段 D 的整定与辨识
和阶段 E 的策略对比都在这里做。实验室那个 6×4×1 m 水池**只是真机场地约束，不进仿真主线**。

理由（算过的，不是偏好）：1 m 水深下艇轴潜深只能取 0.5 m = 2.1 倍艇径，
自由液面影响要 3 倍艇径以上才可忽略，而插件对潜深和壁面距离完全不敏感、常系数照施加，
等于拿无界流系数在三面受限域里用；T0c 的恒力测速需要 19 m 直线段、水池只有 6 m；
0.56 m/s 配 `r=0.3` 的回转直径 3.73 m、池宽 4 m 转不开；声呐量程 3.0 m 在 6×4 m 池里全程见墙，
`d_min` 测的是离墙距离而不是离障碍距离；单次任务 10.7 s / 6 m，`L` 与 `T` 区分不出五个策略。

若日后要做受限水域的对比，作为 T16 三个世界之外的**额外可选场景**单独加，
不改阶段 D 的任何整定工况。

`[TODO]`：障碍直径、通道宽度、初始位置由人定，定完写进 `docs/week8/scenario_table.md` 的初版。

**验收**：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_scene_obstacle spawn_z:=-8.0 enable_controller:=false
ros2 topic echo /scan --once --field ranges
```

**判据**：

- 两个场景都能起，无报错。
- 单障碍场景：正前方 1.5 m 处对应角度扇区的 `ranges` 读数 = 1.5 ± 0.1 m。
- 窄通道场景：两侧对应角度的最小值 ≈ 0.6 m（通道半宽）。
- 场景 SDF 里的坐标与 `scenario_table.md` 初版一致。

### T11 避障节点骨架 + 策略接口

**目的**：先把接口和一成不变的骨架落地，策略留空。

**前置**：T10c 与 T10d 必须先完成。当前 `/cmd_vel` 还是开环力指令，`angular.z` 没被读取，策略输出的 `wz` 无处可去。

**转向能力边界（2026-12-08 更新）**：原「现行 roll 配置下持续转向超过约 3.5 s 就横滚失稳」**已过期**——那是 `kd=0.746` 时的结论。运行时 `kd_roll=0.3` 下 M1 连续回转 40 s，
`peak|p|=0.3306 rad/s` 在 0.35 限内、相邻爆发包比 1.0047 收敛，**不再有 3.5 s 限制**。
但水平面机动只在 `|wz| ≤ 0.3 rad/s` 下验证过（M1/M2/M3 全部如此），更高转向率属未测区间。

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

2. 只有一个策略类 `ApfPolicy`，不需要 pluginlib / 工厂：L1 是唯一实现，注册机制是空转。
3. 骨架负责：scan 极坐标转最近点、`d_min` 与 `d_front` 计算、安全钳位、门控判决、发布。
4. 骨架先跑通、策略先返回零，再填 APF。

**三项参数已定（2026-12-08）**：`v_max = 0.30 m/s`，`w_max = 0.30 rad/s`，
`d_safe = 1.30 m`。`w_max` 的依据是 T10d 的水平面验证包络
（M1/M2/M3 均在 `|wz| ≤ 0.3` 下通过）；超过 0.3 是在未测区间里下发指令，
不得为了演示效果调高。`v_max = 0.30 m/s`，依据是 T10c/T10d 已验证的水平速度与操纵包络。
`d_safe = 1.30 m`，依据是弱侧实测 `r=0.205 rad/s` 对应回转半径约 `1.46 m`：
在 `v=0.3 m/s` 下，横向偏移近似 `s^2/(2R)`；`s=1.0 m` 约 `0.34 m`，刚好用完
障碍表面到艇体半宽所需的 `0.15+0.19=0.34 m` 净空，而 `s=1.3 m` 约 `0.58 m`，
留有约 `0.24 m` 余量。`/scan` 的 `d_min` 已是到障碍表面的距离，不再叠加障碍半径。

**其余参数定稿（2026-12-11 与 `src/auv_control/config/avoidance.yaml` 对齐）**

| 参数 | 值 | 依据 |
|---|---|---|
| `cloud_policy` | `P0` / `P1` / `P2` / `P3` | 由 `run_matrix` 显式传入，不写死 |
| `v_slow` | 0.20 m/s | 高风险档下限，推导见 T15 |
| `w_d / w_v / w_e` | 1.0 / 0.05 / 0.05 | 见 T15 的量级论证 |
| `v_ref / e_ref` | 0.30 m/s / 0.20 rad | 同上 |
| `R_cloud / R_lo / R_hi` | 0.0 / 0.36 / 0.47 | `R_cloud=0.0` 是预测净空达到 `d_safe` 的位置，不是手挑的数；其余见 T15 |
| `poll_period_p1` / `poll_period_p2` | 0.1 s / 1.0 s | P0 与 P3 不轮询，P3 由门控触发 |
| `cloud_timeout_s` | 2.0 s | 大于 netem 1000 ms 档的两倍 |
| `latest_reply_only` | true | 旧回复一律丢弃 |
| `max_inflight` | 4 | P1 的 10 Hz 真发靠它限流 |
| `noise_gate_pct` | 0（跑批）/ 3（抗噪小表） | 见 7.2 条 |

`policy_id`、`b3_always_on`、`b4_trigger`、`b4_fallback` 四个参数**删除**。L1 常开已经是唯一的运行方式，不需要开关；B4 不存在，它的两个参数一并删。

**定稿 yaml（Codex 连注释一起照抄，不要自作主张保留旧键）**

```yaml
# 2026-12-11: frozen. L1 is the only local policy and runs always on.
# Changing v_max or wz_max requires rerunning the T10d envelope.
# d_safe and the three R thresholds are policy-layer parameters and do not.
cloud_policy: P0      # P0 | P1 | P2 | P3, run_matrix passes this in
v_max: 0.3
wz_max: 0.3
v_slow: 0.2
d_safe: 1.3
scan_frame: horizontal_lidar_sensor

# L1 terms. There is no attraction term and no GNRON.
approach_term: true
k_r: 0.15             # m^2/s, gives v_perp = v_y_max at d = 0.69 m with d0 = 1.3
d0: 1.3               # m, equals d_safe on purpose
k_psi: 0.5            # 1/s, 30 deg bearing gives 0.26 rad/s
wz_min_turn: 0.1      # rad/s, tie-break when the obstacle is dead ahead
v_y_max: 0.10         # m/s, raise to 0.15 only if the vy step test shows t_s > 0.5 s
side_hysteresis: 0.10  # m, switch avoidance side only when the other side is 0.10 m cleaner

# Gate weights. Distance is not saturated; speed and heading terms are saturated at 1.
w_d: 1.0
w_v: 0.05             # gate term only; L1's approach term has its own weight
w_e: 0.05
v_ref: 0.3
e_ref: 0.2

R_cloud: 0.0          # exactly where the predicted clearance reaches d_safe; not a hand-picked number
R_lo: 0.36            # d = 0.832 m
R_hi: 0.47            # d = 0.689 m

tau_dwell: 0.5        # s, applied in both directions
kappa: 1.0
sigma0: 0.05          # rad
gamma: 0.2            # 1/s

# Cloud client (T19R). base_url and api_key come from env, never from here.
poll_period_p1: 0.1
poll_period_p2: 1.0
cloud_timeout_s: 2.0
latest_reply_only: true
max_inflight: 4
depth_hold_m: -8.0    # scene depth held by the onboard loop; the client never actuates z
depth_tol_m: 0.15     # max allowed |z - depth_hold_m|; breaches mark the episode invalid

# Gate-input noise for the robustness table only; 0 for the 510 runs.
noise_gate_pct: 0
```

**这个文件由代码侧改，不由文档侧改**：新键必须与读取它的代码在同一个 commit 里落地，否则控制器启动时读到一半新一半旧。Codex 改完后**必须重启一次 `depth_attitude_controller` 与 `auv_local_avoider`**，确认没有 `parameter not declared` 报错。

`d_safe` 与三档阈值是策略层参数，不进被控对象，改它们**不需要**重跑 T10d 包络；要重跑的是 T10b 通道几何核对与 T15 门控单测。只有改 `v_max`/`wz_max` 才需要重跑包络。

**激光雷达坐标约束（T11 实测）**：`/scan` 距离原点是
`horizontal_lidar_sensor`，位于 `base_link` 前方 `0.22 m`、上方 `0.13 m`，
不是 `base_link` 中心。贴艇侧障碍实测出现在 `102-103°` 波束而非 `90°`；若策略
把波束角直接当作机体系 LOS，在 1 m 距离上会产生约 `12°` 的方向误差。因此策略
必须通过 TF / `scan_frame` 将回波方向变换到机体系，不得假定传感器位于
`base_link` 中心。`d_min` 标量可直接使用，波束方向不可直接当作机体系方位。

**航向不对称（必须处理）**：M3 实测同一指令下左右转向速率不等——
`wz=+0.3 → r=0.205 rad/s`，`wz=−0.3 → r=−0.374 rad/s`，相差约 1.8 倍。
**策略与规划不得假设左右对称**：
- 策略输出的 `wz` 是"想要多少"的请求，实际响应会按上面比例偏；
  若某策略依赖"左转右转等速"，它会在左转侧严重欠转
- 评估指标（如绕障成功率、路径长度）要按左/右分别统计，不得合并成一个数平均掉
- 若后续要消除该不对称，属控制器改造（推进器/阻尼模型不匹配），
  **不在本阶段范围内**，本阶段按实测不对称设计、按实测不对称验收

**验收**：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-8.0 enable_controller:=true
ros2 run auv_control auv_local_avoider --ros-args -p cloud_policy:=P0
ros2 topic hz /avoidance_state        # 期望 ≈ 10 Hz
ros2 topic echo /avoidance_state --once
```

**判据**：`/avoidance_state` 10 Hz ± 1；`d_min` 在空世界时为量程上限；`speed_tier` 恒为 0；`/cmd_vel` 等于 `/goal_cmd_vel`（策略全零，不干预）。

**前置检查（2026-12-11 下调优先级，不再阻塞 T12）**：\(v_y\) 闭环从未验收过——T10c 只覆盖 \(v_x\) 与 \(w_z\)，`sway_vel_pid_` 有代码没实验；T10d 的 M1–M4 也都在 \(v_x=0.3\) 下测。L1 的主要逃逸手段是转向，\(v_y\) 只做辅助，所以这组阶跃决定的是 `v_y_max` 取 0.10 还是 0.15，不是 L1 能不能用：

- \(\pm v_y\) 分别测，不得左右平均；同时给 \(v_x=0.2\)；
- 档位 0.05 / 0.10 / 0.15 m/s，稳态误差 <10%，并记录整定时间 \(t_s\)；
- 用 `/odom` 反馈跑。**T7b（伪 DVL）不做、无 `velocity_source` 参数**，见 part-01 §2.1 与改卡清单 §7.2；
- \(t_s>0.5\) s 时，横向档位上限从 0.10 提到 0.15：几何账是弱侧 0.3 m/s 需要 \(v_y\ge0.084\)，而一阶滞后 0.5 s 会把 0.10 档的实际横移从 0.19 m 压到 0.141 m，加转向 0.111 m 合计 0.252 m < 0.27 m，账就不平了。

**L1 的三路输出与合成（2026-12-11 定稿，安全关键，禁止矢量相加）**

```text
# 输入：/goal_cmd_vel（机体系） /scan /odom
# 每拍先算：全周 d_min、d_front（±25° 扇区）、前向候选及 v_r

# v_r = -(d_min[k] - d_min[k-1]) / dt，接近为正；首帧或任一帧无有效回波时 v_r = 0。
# 建议 clamp 到 [0, 1.0] 只作脏数据防护；两处消费端已有上界，不作为判据。

# 1 纵向：只取小，不加斥力
v_par  = min(v_goal_par, max(v_slow, v_max * (1 - R / R_hi)))
k_stop = clamp((d_front - 0.25) / 0.10, 0, 1)
v_par  = v_par * k_stop

# 2 横向：斥力的侧向投影，次要通道
#    [·]+ 必须在最内层：forward_range >= d0 时斥力为零
v_perp = clamp(+k_r * max(0, 1/forward_range - 1/d0) * (1 + max(0,v_r)/v_ref) * side, ±v_y_max)
# side 是规避方向（+1 左/+y/+wz），不是障碍所在侧。

# 3 转向：主要通道
wz     = sat(-k_psi * forward_beta + tie_break, +/- wz_max)
# side 状态机（统一处理方向选择与死区滞回）
有效回波 = 有限且落在 [range_min, range_max]；Infinity、NaN、超量程都不参与。
# d_min 保持全周、雷达原点的原始最小量程，仍用于诊断和风险 R。
# 对每个有效回波应用到 base_link 的 TF；在 x_body > 0 的整个前半平面中
# 按原始雷达量程选最小值，并保存同一束回波的 forward_range、x/y 和 forward_beta。
active = has_forward_return && forward_range < d0
inactive:
    完整透传 goal；重置 side 的已初始化状态，下次激活重新选择。
    后方最近点仍记录到 d_min，但既不接管输出，也不遮蔽前方候选。
active 首次进入:
    |forward_beta| >= 5° 时 side = -sign(forward_beta)。
    死区内选择更干净的左右扇区，差值 < 0.01 时默认左。
active 持续期间:
    不再按 forward_beta 符号覆盖 side。
    仅当 d_other > d_this + side_hysteresis 时翻转。
# 后方回波的 ±π 表示跳变不会触发 side 翻转。
# active 输出仍为绝对三轴命令，禁止与 goal wz 相加。

# d_left / d_right 是左 [+10°, +80°]（i∈190..260）/右 [−80°, −10°]（i∈100..170）
# 扇区内有效回波的最小值；扇区内无有效回波时，仅为这项左右比较取 range_max。
```

- **正部截断与无前向回波透传**：无前向有效回波或 `forward_range ≥ d0` 时透传，不用哨兵值推算方位。原有 `closest_*` 和 `forward_relevant` 诊断仍描述全周最近点；新增 `has_forward_return`、`forward_range`、`forward_beta` 和相应的 `base_link` x/y 描述 L1 候选。

- `d_front` 取前向扇区 ±25° 内的最小距离，**不用全局 `d_min`**：走廊里最近的是墙（0.4 m），用全局会误停；±25° 在走廊里读到的是 `0.4/sin25°=0.95 m`，不会触发。
- `v_slow` 这个下限只在 `d_front ≥ 0.35 m` 时成立，低于它按 `k_stop` 线性收到 0。
- **转向是主要逃逸手段，横移是辅助**。依据：纵倾艇体的偏航权限 \(0.205\sim0.374\) rad/s 已在 T10d 的 M1–M4 验收，而 \(v_y\) 闭环从未验收。若 \(v_y\) 阶跃不过，L1 仍有逃逸能力；反之只靠 \(v_y\) 则完全没有。
- 左右转向不对称（强侧 1.8 倍）意味着同一个 `wz` 指令在两侧转角不同。**不要为此加对称补偿**，按实测不对称实现、按实测不对称统计。
- **禁止矢量相加**：引力与斥力相加会互相抵消。这里的纵向是"取小"，横向与转向是独立通道，三者不合并成一个向量。

**`e` 的定义（门控第三项用）**：`e = |psi_cmd - psi_est|`（rad，wrap 到 ±pi），来源为 `goal_commander` 发布的 `/goal_heading_error`，`|v_goal| < 0.05 m/s` 时取 0。**不引入 `/goal_pose`**；`/goal_heading_error` 只传航向误差标量，不是目标点话题。

---

### T11c goal_commander 任务层（2026-12-11 新增，T12 的前置）

**为什么必须加**：全仓库没有任何节点发布 `/goal_cmd_vel`。删掉引力项之后 L1 只做修正、不产生前进方向，主速度全靠这个话题；没有它，B 批 30 个随机布局的 `SR` / `L` / `T` 三个指标没有定义，云端的建议也没有服务对象。这不是为演示造基础设施，是实现 T11 契约里本来就写着的"来自外层目标"。

**改动**：新增 `src/auv_control/scripts/goal_commander.py`，节点名 `goal_commander`，10 Hz。Python 足够，不上 C++。

- 参数：`goal_x`、`goal_y`、`cruise_speed`（默认 0.3）、`goal_tol`（0.3 m）、`k_yaw`（1.0 s⁻¹）、`wz_max_task`（0.3 rad/s）。
- 订阅 `/odom`；发布 `/goal_cmd_vel`（`geometry_msgs/Twist`，**机体系**）。
- `psi_goal = atan2(goal_y − y, goal_x − x)`，`e_psi = wrap(psi_goal − psi)`；
- `psi` 必须由 `/odom` 姿态四元数实测 yaw 得到，不得假设初始 yaw 为 0；
- `vx = cruise_speed · max(cos(e_psi), 0)`，`vy = 0`，`wz = clamp(k_yaw · e_psi, ±wz_max_task)`；
- 到点距离 < `goal_tol` 时发布全零并置 `done`（日志里落一次）。

**这是任务层，不是避障层**：不进论文的贡献叙述，论文里一句话带过——"the goal is given as a waypoint and tracked by a proportional heading law"。

**验收**：`world_name:=auv_underwater`、无控制器扰动时，从 `(0,0)` 到 `(2.5, 0)`。

**判据**：

- `t_start` 定义为首个满足 `|/goal_cmd_vel.linear.x| > 0` 的仿真时刻，`t_done` 定义为 `done` 日志对应的仿真时刻（或首次 `/goal_cmd_vel` 全零的时刻）；`T = t_done − t_start`，到达时间 `7.4 s ± 0.4 s`（2.2 m / 0.3 m/s = 7.33 s，加速段约 0.17 s）；`SR` 记录超时前是否触发 `done`；路径长度 `L` 统计至 `done` 为止；
- `done` 在距离首次进入 `goal_tol` 时触发且只触发一次；最终静止距离只记日志、不设门槛。基准记录为净位移 0.037 m、最大前移 0.108 m（`logs/t10c_zero_round/run3/Z/z.csv` 的 `vx_zero` 段）；
- `wz` 全程不超 0.3 rad/s，`vx` 不超 0.3；
- `done` 之后 `/goal_cmd_vel` 三个分量全为 0 并保持；
- 60 s 内不震荡（`wz` 符号翻转 < 5 次）。

**第 0 步验收（只验计算逻辑）**：启动 `auv_underwater`，`enable_controller:=false`；`/odom` 由 Gazebo `OdometryPublisher` 提供，`e_psi` 必须用 `/odom` 实测 yaw 计算。分别用 goal `(2.5, 0)`、`(0, 2.5)`、`(0.2, 0)` 验证方向、限幅与 done；每个 case 都重启一次 `goal_commander` 节点。

**与云端的关系**：`/cloud_setpoint` 由避障节点在 `v_par` 之前接收（T19R 才接真服务）。链路固定为

```text
goal_commander -> /goal_cmd_vel -> auv_local_avoider (L1 + 门控) -> /cmd_vel -> controller
```

**L1 永远是最后一道**，云端建议只在 L1 之前替换标称速度，不得绕开安全钳位。

---

### T12 APF 单档实现（L1，两项全开）[2026-12-11 由三档收缩]

**为什么收缩**：原先藏在三个布尔开关后面的是 B1/B2/B3 三档消融。既然论文不再做多策略对比，这三档就没有实验价值；留三个开关只是让代码可排障。实现仍按两个布尔项写，跑实验时恒为全开。

**目的**：产出唯一的安全层 L1 = 纯斥力安全滤波器 + 转向规则，10 Hz 常开。

**改动**：实现 `ApfPolicy`，输出三路 `(v_par, v_perp, wz)`，合成规则照上文"三路输出与合成"的代码块，不要自行改写。

**启动断言（第 2 步）**：节点启动时要求 `/scan` 的 `ranges.size() == 360`、`|angle_increment − π/180| < 1e-6`、`|angle_min + π| < 1e-6`；任一不满足即拒绝启动。

- 斥力为 `k_r * max(0, 1/forward_range − 1/d0)`，仅在前向候选有效且 `forward_range < d0` 时生效，侧向符号由规避方向 `side` 决定；
- 接近速度项：乘 `(1 + max(0, v_r)/v_ref)`，迎面提前加大、远离减弱，不单独成项；
- 转向连续项为 `sat(-k_psi·forward_beta, ±wz_max)`；`side` 的 5° 死区、左右净空选择与 0.10 m 滞回统一按上方状态机处理；
- **没有引力项、没有 GNRON、没有 `distance_to_goal` 依赖**。

**参数取值（2026-12-11 定，用户可改）**：`k_r = 0.15 m²/s`（解析推导：令 `d=0.69 m`、`d0=1.3 m`、`v_r=0` 时 `v_perp` 恰为 `v_y_max=0.10`，即 `0.10/(1/0.69−1/1.3)=0.147`，取 0.15）、`d0 = 1.3 m`（取 `d_safe`，让 L1 与 R 在同一距离开始动作）、`k_psi = 0.5 s⁻¹`（30° 方位给 0.26 rad/s）、`wz_min_turn = 0.1 rad/s`（人工给定，无解析依据）。`k_a` 与 GNRON 缩放指数随引力项一并取消。

**验收**（场景用 T10b 的 `auv_scene_obstacle`，另加 `auv_scene_channel`）：`goal_commander` 的 goal 设在正前方 4.5 m（障碍中心在 1.5 m，即目标在障碍后方 3 m），`cruise_speed 0.3`。不需要 `/goal_pose` 话题。

**判据**：

- L1 能绕过单障碍并继续沿 `v_goal` 前进 3 m 以上，不与障碍接触；窄通道允许慢但要能走通，失败时记录停滞点坐标与 `d_min`。
- 同一个 seed 连跑两次，轨迹逐点差 < 1 cm（仿真确定性自检）。
- `/avoidance_state` 的 `d_min` 在单障碍场景为 **1.13 ± 0.05 m**：障碍中心 1.5 m − 传感器前移 0.22 m − 障碍半径 0.15 m = 1.13，实测再带约 +1% 的比例偏差（`reports/t11_scan_convention.md` 的拟合 `a = 1.009`）。写成 1.28 或 1.5 都是把口径搞错了。
- 第 3 步记录 side 翻转次数、左右扇区分别的 `d_min`、以及 `done` 后最终静止距离；最终静止距离只记录，不判定。

**判据前提（2026-12-08 更新，`d_safe=1.3` 已定）**：`d_min` 是传感器原点到障碍表面的距离。1.2 m 通道中线 \(d=0.6\)、\(R_d=0.538w_d\)，已进慢档。**0.8 m 变体不建**：1.2 m 就够演出慢档与云拒绝，更窄只是把裕度再压 0.09 m（仿真接触时传感器读数 0.21 m，仅高于盲区 0.01 m），多一天建模换不到新结论；0.692 只在换算里留作对照。旧注记里的 0.48 是减掉艇体半径后的净空，与 R 的口径不一致，已作废。

直通道两侧斥力横向抵消，L1 不会被困；本卡只验单障碍绕行与通道内不撞、能走通。

**v_y 阶跃的定位（2026-12-11 下调优先级）**：转向已验、\(v_y\) 未验。L1 的主要逃逸手段是 `wz`，`v_y` 是辅助通道，所以这组阶跃**不再阻塞 T12**：先按 `v_y_max = 0.10` 实现，阶跃结果只决定后续是否提到 0.15。若 \(v_y\) 闭环完全不收敛，就令 `v_y_max = 0`、L1 只靠转向，并在论文里如实写"横移通道未闭环、未使用"。

---

### T12b APF 加动态接近项（原 B2）[已并入 T12，2026-12-11 随 B 阶梯作废]

原卡内容并入 T12 的 `approach_term` 布尔项，作为 L1 的组成部分，不再单独消融。

---

### T13 改进 APF（原 B3：GNRON）[2026-12-11 取消，不进 T12]

GNRON 随引力项一并删除（没有引力就没有目标附近局部极小，它没有作用对象）。`gnron` 参数与缩放指数不再出现在代码和 yaml 里。

---

### T14 VO（原 B4：速度障碍）[已作废 2026-12-11]

**作废理由**：B 阶梯整体取消，L1 是唯一的本地策略，不存在"按 \(R\) 切 VO"这一层。移动障碍场景（T16）仍保留，用来验 L1 + 门控在动障下的表现，但**不再实现 VO**。

`VelocityObstacle` 类、时间视界 `tau`、B4 与 B3 的对比判据全部不执行。`avoidance.yaml` 里的 `b4_trigger`、`b4_fallback` 两个参数一并删除。以下原卡内容仅作存档。

**原目的**：处理移动障碍。APF 只看距离，看不到相对速度。

**原改动**：实现 `VelocityObstacle`：由 `d_min` 对应的障碍点与相对速度，构造速度障碍锥，选锥外最近可行速度。

**原判据**：B4 与 B3 对比，B4 的 `d_min` 更大（更安全）且碰撞率为 0；在静态窄通道场景 B4 不劣于 B3。

---
