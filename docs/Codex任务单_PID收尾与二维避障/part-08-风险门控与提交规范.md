### T15 风险门控（P3）

**目的**：论文的核心方法。用单一风险评分 \(R(t)\) 决定两件事：云端是否放行、是否降速。**门控不决定"要不要避障"、也不承担安全**——L1 全程在跑。

**为什么改口径（2026-12-08）**：旧口径把 cruise 定义成"完全不避障"，于是 \(R_{lo}\) 与 \(R_{hi}\) 之间是盲区：离墙 0.6 m 却按纯跟踪跑。而且旧口径要求"1.2 m 通道保持 cruise"，与"触发要来得及"互斥：\(R_{hi}>0.538w_d\) 时触发点 \(d<0.6\) m，0.3 m/s 只剩 1.6 s，弱侧横移 0.111 m，绕不开 0.27 m。两条不能同时成立，所以安全交给常开的 L1，R 只做调度。

**改动**：

1. 计算 R：距离项不做正部和上限饱和，速度项与航向项分别饱和到 1：

```text
d_pred = max(0, d_min - max(0, v_r) * tau)
tau = cloud_timeout_s
R = w_d * (1 - d_pred / d_safe)
  + w_v * min(1, max(0, v_r) / v_ref)
  + w_e * min(1, max(0, |e| - sigma) / e_ref)
```

距离项不做正部和上限饱和，因此开阔水域允许 `R` 约为 -6.69；速度项与航向项分别饱和到 1，避免它们单独无界增长。`d_pred` 使用预测净空，但 speed tier 使用瞬时距离：`tier_proximity = min(1, 1 - d_min/d_safe)`，不用 `d_pred`。

三个输入的来源定死（2026-12-11）：`d_min` 与 `v_r` 来自 `/scan` + `/odom`，`e` 取 **`|psi_cmd - psi_est|`**（rad，wrap 到 ±pi），由 `goal_commander` 发布的 `/goal_heading_error` 提供，`|v_goal| < 0.05 m/s` 时取 0。**不引入 `/goal_pose`**；`/goal_heading_error` 只传航向误差标量，不是目标点话题。

2. 两档调度（不是三态避障，也没有 VO 分支）：

| 条件 | 云端放行 | 速度 |
|---|---|---|
| \(R < R_{cloud}\) | 放行 | \(v_{\max}\) |
| \(R_{cloud} \le R \le R_{hi}\) | 拒绝 | \(v_{\max}\) |
| \(R > R_{hi}\) | 拒绝 | \(v_{slow}\) |

L1 在所有档位都跑、同频。`/avoidance_state[0]` 记 `speed_tier`（0=nominal，1=slow），不再表示"有没有避障"。

3. 滞回与 dwell：进 slow 档要 \(R>R_{hi}\) 持续 `tau_dwell`，回 nominal 要 \(R<R_{lo}\) 持续 `tau_dwell`。**双向都要 dwell**，单靠带宽挡不住持续数秒的转向误差。

4. \(\sigma(t)=\sigma_b(t)(1+\kappa\max(0,R))\)，\(\sigma_b(t)=\sigma_0 e^{-\gamma t}\)。R 与 σ 循环依赖，统一用**上一拍的 R** 计算本拍的 σ，上一拍不存在时 R 取 0；t 从 `goal_commander` 首次发出 `linear.x > 0` 起算。

5. `N_switch` 累计档位切换（进入与退出都计）；`N_cloud` 累计**客户端真实发出请求的次数**（由 `/cloud_request` 上升沿计，不再用 `/cloud_admit`）。

**参数已定（2026-12-11，不要再问）**：`tau_dwell = 0.5 s`、`kappa = 1.0`、`sigma0 = 0.05 rad`、`gamma = 0.2 s⁻¹`。干跑 12 次后再调，调之前的判据按这组值写。

**门控输入抗噪（替代 T7b）**：`noise_gate_pct` 参数（默认 0）。非零时对进入 R 计算的 `d_min` 与 `v_r` 各叠加相对噪声 \(N(0,\,(p\cdot|{\cdot}|)^2)\)，**只扰动门控输入，不扰动 L1 的斥力、不扰动任何 PID 增益**。用途见改卡清单 §7.2 第 3 条，单列一张小表，不进 510 矩阵。

**验收**（不需要真实避障，先验门控逻辑）：

```bash
# 写成 ament_add_gtest 目标，不是 ros2 run 的裸可执行
colcon test --packages-select auv_control --ctest-args -R risk_gate
```

`CMakeLists.txt` 里加 `ament_add_gtest(test_risk_gate test/test_risk_gate.cpp)` 并配好 `ament_target_dependencies`。现在 `CMakeLists.txt` 一个测试目标都没有，也没有 `ament_lint_auto`，要一并补上。

**判据**：

- 喂**完整 R**（三项合成），不是只喂距离项。
- R 在 \(R_{lo}\) 与 \(R_{hi}\) 之间抖动（幅度小于带宽），`speed_tier` 不切换，`N_switch` 不增。
- R > \(R_{hi}\) 但持续 < `tau_dwell`，不切换；持续 ≥ `tau_dwell`，只切换一次；回 nominal 同样要 dwell。
- 边界用 \(R_{hi}\pm0.01\) 断言：\(d=0.689\) 对应 \(R=0.47\)，规则是严格大于，不能用恰好等于的点。
- 当前 P3 `/cloud_admit` 判据：**TODO(T19R): not implemented yet**。目标边界为 `R_cloud=0` 且严格小于才放行：`R=-0.01 -> true`、`R=0.00 -> false`、`R=+0.01 -> false`。

**通道场景判据（2026-12-08 定）**：从开阔水域起步；通道窗口用 SDF 入口/出口截面的 x 坐标定义，goal 设在出口外 5 m；窗口内新增 admission = 0，整段 \(N_{switch}=2\)，并单独记录退出时刻的 \(N_{cloud}\)。**不要断言整段 \(N_{cloud}=0\)**——起点在开阔水域时 \(t=0\) 就可能已经计一次。

---

## 8 阶段 F：场景与指标

### T16 场景扩展（三世界 + netem）

**目的**：论文 Table I 的场景条件必须可复现。T10b 已有单障碍与窄通道两个基础场景，这里补移动障碍，并把网络退化作为**运行条件**而不是一个新世界。原计划中的"四个世界"减为三个世界加一层 netem。

**改动**：在 T10b 基础上补 `auv_scene_moving.sdf`（横向穿越的移动障碍），并加 launch 参数 `scenario:=sparse|channel|moving`，内部映射到对应 `world_name`。移动障碍用 `gz` 的 velocity command 或 `Trajectory` 插件驱动，参数写进注释。

**`auv_scene_channel_degraded.sdf` 已作废（2026-12-08）**：退化链路是网络时延与丢包，不是几何差异，复制一份世界会增加同步维护量却测不出新东西。改用 `tc netem` 在 `channel` 场景外层包一层，三档条件 `300 ms / 1000 ms / 2% 丢包`，由启动脚本施加并在 CSV 的场景列记成 `channel_netem_300ms` 等。备选方案（若容器内没有 `NET_ADMIN`）：在桥接层按时间戳丢弃消息，等价但侵入代码，先用 `tc` 试。

`[TODO]`：移动障碍速度、穿越时刻、通道退化条件的具体定义由人定；论文写了的场景参数必须与 SDF 一致。

**验收**：

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater scenario:=moving spawn_z:=-8.0
```

**判据**：三个世界都能通过 `scenario` 参数起；移动场景下障碍位置随时间变化（`ign topic -e` 或 `/scan` 序列能看出）；`tc netem` 三档条件能在 `channel` 场景上正确施加（用一次 ping 或 `/scan` 时间戳间隔核对实际时延），且 CSV 场景列与施加条件一致；场景参数与 `docs/week8/scenario_table.md` 完整版一致。

---

### T18 指标记录与跑批（2026-12-08 合并原 T17/T18）

**为什么合并**：记录器与跑批共用同一套 episode 启停、同一个结果目录、同一份场景参数。拆两张卡会各自实现一遍启动与落盘，再花时间对齐两份实现，合并成"单次运行脚本 + 循环脚本"两层。

**目的**：Table I 的十列全部要有来源，不能事后补；跑批只负责循环与落盘。

**改动（单次运行）**：新增 `auv_control/scripts/run_experiment.py`，订阅 `/odom`、`/scan`、`/avoidance_state`、`/cmd_wrench_applied`，一次运行输出一行汇总 + 一份轨迹 CSV：

```text
CR, d_min, SR, L, T, E_cmd, N_switch, N_cloud, RMSE, SAT, depth_off_m, depth_hold_ok
```

末两列 `depth_off_m`、`depth_hold_ok` 是**诊断列，论文 Table I 仍只印前十列**。`depth_off_m` 是每拍 `|z + 8.0|` 的最大值，`depth_hold_ok` 是布尔，都从 `/odom` 的 `pose.position.z` 算，不新增订阅。

前十个量的定义写进脚本头部注释，与论文 Section V.A 逐字对应。`E = Σ f_i² Δt` 取 `thruster_i/thrust`，但这个话题是分配器发出去的、在 Thruster 插件 `max_thrust_cmd` 钳位之前，**它本身就是指令值**，仿真里没有施加后的推力回读。所以指标命名为 `E_cmd`，论文里也写 `E_cmd`，不要写"实际推力"。若要发钳位后的量，需要改插件侧，本单不做。

`N_cloud` 改为**真实请求数**：由 T19R 客户端在每次实际发出 HTTP 请求时把 `/cloud_request` 置真一拍，记录器数上升沿。列名不变，含义从"放行次数"变成"发出去的次数"——这两者在 P1/P2 下不同（轮询不看门控），在 P3 下相同。论文里写清是哪一种。

**验收（单次）**：单次运行产出 1 行 CSV + 1 份轨迹 CSV。

**判据（单次）**：每个指标都有非 NaN 值；`L` 与轨迹积分一致（误差 < 2%）；`E` 在悬停时为正值（推进器在抵消浮力）。

---

#### T18 跑批层：固定场景全消融 + 随机布局泛化 + netem 敏感性

**目的**：填满论文两张表。固定场景负责 P0–P3 的干净对照，随机布局负责泛化成功率，netem 负责云端链路的敏感性。

**改动**：`scripts/run_matrix.sh` 循环调用 `run_experiment.py`，分三批（**2026-12-11 换 510 次矩阵，原 480 行作废**）：

| 批次 | 调用策略 | 条件 | 重复 | 行数 |
|---|---|---|---|---|
| A 固定场景 | P0 / P1 / P2 / P3 | sparse / channel / moving | 5 | 4×3×5 = 60 |
| B 随机布局 | P0 / P1 / P2 / P3 | 30 个布局（8/16/24 障碍各 10） | 3 | 4×30×3 = 360 |
| C netem | P1 / P3 | 5 个稀疏布局（8 障碍档 seed 0–4）× 300 ms / 1000 ms / 2% 丢包 | 3 | 2×5×3×3 = 90 |

合计 **510 行** + 表头。P0 是"只有本地 L1、完全不开云"的对照臂，也是 510 次里唯一不依赖云端服务可达的臂，**不能省**——没有它就没有"云到底有没有用"的基线。

四臂定义：

| 臂 | 调用策略 |
|---|---|
| P0 | 不调云，只有 L1 |
| P1 | 10 Hz 轮询真发 HTTP，`max_inflight=4` |
| P2 | 1 Hz 轮询真发 HTTP |
| P3 | 风险门控（本文方法），\(R < R_{cloud}\) 才发 |

B0（服务器独占、本地不开）只作 upper bound，10 布局 × 3 = 30 次，**不计入 510**，论文里写明实际布局数。

C 批取 P1 与 P3 两臂，就是为了把"降级网络下门控是否有用"做成对照：P1 在 1 s 延迟下会把 10 次/秒的请求全堵在队列里，P3 只在放行时发。**"云端整体挂掉"不进 510 矩阵**，由 T19R 的验收单独测（见该卡第 4 条）。

**布局生成（新增 `scripts/gen_layouts.py`）**：10×10 m 场，0.3 m 圆柱，障碍数 8/16/24 各 10 个布局，固定 seed。生成后必须过可达性检查：按 \(0.12+0.05\) m 膨胀的栅格上 A\* 能找到 start→goal 才入库，否则重采样；start 与 goal 各留 1 m 净空。SDF 写进 `worlds/layouts/`，参数与 seed 写进 `scenario_table.md`。

**重复次数与随机源**：仿真本身确定性，A 批重复 5 次、B/C 批 3 次，靠注入扰动让重复有意义：

1. 每次运行扰动初始位姿：位置 ±0.1 m（x/y/z 独立均匀）、姿态 ±2°（roll/pitch/yaw 独立）。
2. 种子按 `seed = base_seed ^ (run_index × 0x9E3779B1) ^ layout_seed` 派生，每个（配置，条件，run）唯一。**禁止用同一组固定种子**。
3. **噪声口径（2026-12-11 更正，原"IMU + 伪 DVL + 伪 UGPS 必须开着"作废）**：跑批只需确认两件事——**深度通道噪声在开**（`depth_sensor.yaml`）、**`/scan` 是真渲染不是真值**。IMU 不在控制回路里（控制器不订阅 `/imu/data`），DVL 与 UGPS 的仿真节点不存在也不建（T7b 不做），所以 `velocity_source` 这个参数根本不存在，不要去加。

`base_seed = 20261225`，写进 `run_matrix.sh` 参数，不硬编码在循环里。

**验收**：

```bash
bash src/auv_control/scripts/run_matrix.sh
wc -l results/matrix_*.csv    # 期望 510 行 + 表头
```

**判据**：

- 行数 assert 510，无 NaN，无中断；**RTF/掉帧复测（T8）从建议改为必须**——510 次规模下掉帧会污染全部指标。
- A 批：P0 的 `SR` 是本地安全层的能力上限，P1/P2/P3 都不得低于 P0；P3 的 `N_cloud` 必须显著小于 P1（至少低一个量级），否则门控等于没开。
- B 批：P3 的 `SR` 不低于 P0、且 `N_cloud` 随障碍密度上升而上升（8 障碍档 > 24 障碍档）；P1/P2 在 1 s 级延迟下允许 `SR` 下降，但要记录下降幅度。
- B0 只作 upper bound：报告 `L/T/E_cmd` 的下界，不声称本文方法优于它；曲率不可行的布局记 `infeasible`，不计入均值。
- C 批：P1 与 P3 在同一延迟档下对比——`T` 随延迟单调增，P3 的 `SR` 不降幅度大于 P1；出现 NaN 即整批失败。

`[GATE-2]`：全部通过才允许把数字填进论文 Table I。

---

## 9 阶段 G：云端客户端

### T19R 边端云客户端（2026-12-11 替代已作废的 T19）

**作废的是哪一版**：原 T19 是"自然语言指令 → 结构化控制块"的 bridge，订阅 `/llm/command`、校验四字段、发 `/goal_cmd_vel`，已被判定不进本单。**T19R 不是它的复活**：T19R 不下发目标，只把状态摘要送给云、把云返回的限幅建议交给控制器。原来的四字段 `target_depth, surge_vel, yaw_rate, duration` 也不再使用，改用下面的新 schema。

**目的**：让论文里的"真实云端"成立。没有这个节点，`N_cloud` 只能是门控放行次数，论文的核心主张（门控分配云预算）就没有实测支点。

**改动**：新增 `auv_control/scripts/cloud_client_node.py`，Node 名 `auv_cloud_client`，10 Hz 主循环。

订阅：

| 话题 | 类型 | 用途 |
|---|---|---|
| `/avoidance_state` | `std_msgs/Float64MultiArray` | 取 R、`d_min`、`d_front`、`speed_tier` |
| `/odom` | `nav_msgs/Odometry` | 取当前速度、航向、位置 |
| `/goal_cmd_vel` | `geometry_msgs/Twist` | 取外层的目标速度，作为任务语义的一部分 |
| `/cloud_admit` | `std_msgs/Bool` | P3 下由门控决定，P1/P2 恒真 |

发布：

| 话题 | 类型 | 语义 |
|---|---|---|
| `/cloud_setpoint` | `geometry_msgs/Twist` | 云端返回并限幅后的速度建议；超时或校验失败时不发 |
| `/cloud_request` | `std_msgs/Bool` | 每次**真实发出** HTTP 请求时置真一拍 |
| `/cloud_status` | `std_msgs/Float64MultiArray` | `[0] ok` `[1] ttft_ms` `[2] tpot_ms` `[3] queue_depth` `[4] reply_age_ms` `[5] extra_key`（累计被拒的额外键回复数） |

**请求 schema**（`POST {base_url}/v1/chat/completions`，`enable_thinking=false`）：

```json
{
  "task":   {"goal_speed": 0.30, "goal_heading_deg": 12.0, "mode": "track",
             "depth_hold_m": -8.0},
  "state":  {"d_min": 0.94, "d_front": 2.10, "R": 0.31,
             "v_body": [0.30, 0.02, 0.0], "yaw_deg": 12.0, "speed_tier": 0},
  "history": [{"R": 0.28, "action": "nominal", "age_s": 0.2},
              {"R": 0.30, "action": "slow", "age_s": 0.4}]
}
```

`history` 最多 5 条，只放 `R`/`action`/`age_s`，不放原始 scan。

`depth_hold_m` 是**输入侧约束**：告诉模型深度由艇载回路保持在 −8.0 m、不要提深度建议。它不是输出权限。

**响应 schema**（严格三字段，多一个少一个都判失败）：

```json
{"surge_vel": 0.28, "yaw_rate": 0.05, "reason_tag": "slow_down"}
```

- `surge_vel ∈ [0, 0.30]`、`yaw_rate ∈ [-0.30, 0.30]`，出界即钳位并记一次 `clip`；
- `reason_tag` 只能是 `nominal` / `slow_down` / `yield` / `hold` 四个值之一，不在集合内判失败；
- **出现 `depth_set` 或任何未声明的键**：整条判失败、不发布，单独累加 `extra_key`。它与网络失败分开计，因为它反映的是模型不守接口，不是链路问题；
- 解析失败、超时、HTTP 非 200 一律**不发布 `/cloud_setpoint`**，本地 L1 继续跑，不是"发一个零速度"。

**为什么删掉 `depth_set`（2026-12-12 定）**：两条理由，第二条是硬的。

1. `depth_set` 是响应里唯一没有执行通道的字段——`/cloud_setpoint` 只发水平两个分量，深度由 `desired_z = -8.0` 持有。输出 schema 声明的是**权限**，留一个永不执行的字段等于给模型一个它没有的权限。
2. **它会把艇推进 T10d 唯一持续失败的动作类**。M5 是螺旋下潜（转向 + 变深同时做），三档 roll `kp` 全部 FAIL：`peak|p|` 为 1.3378 / 1.4264 / 1.7206、`peak|q|` 为 1.0585 / 1.1262 / 1.2192，限值 0.35，超 3–5 倍（`docs/week9/t10d_maneuvering.md`）。而且运行时 `kd_roll=0.3` 下 **M5 从未测过**，手上那组是 `kd=0.746` 的历史数据（`reports/t10d_maneuvering.md`）。让云端在避障转向中叠加变深指令，等于主动进入一个已知失败且在现行增益下未测量的区间。避障本身也只做水平面（part-07）。

**五件必做**：

1. **有界队列** `max_inflight = 4`。P1 的 10 Hz 真发在 1 s 延迟下会堆请求：超限直接丢弃并累加 `dropped`，不排队、不阻塞主循环。异步取回，主循环不等 HTTP。
2. **只取最新**：`latest_reply_only = true`，回来晚于一个轮询周期的回复丢弃，计 `stale`。`reply_age_ms` 落盘，论文里报它的均值与 95 分位。
3. **超时** `cloud_timeout_s = 2.0`，超时后回退（就是不发布），并计 `timeout`。
4. **云不可用时自证不拖垮**：把 `base_url` 指向一个不存在的端口，跑 10 分钟，要求 `/cmd_vel` 的 10 Hz 不抖、`dropped`/`timeout` 计数正常增长、节点不崩。这条是审稿人会问的"云挂了会怎样"。
5. **深度不由云端改**：`/cloud_setpoint.linear.z` 恒为 0；深度由 `desired_z = -8.0` 持有；记录器每拍算 `|z + 8.0|` 取最大值，超过 `depth_tol_m` 就把该 episode 标 `depth_hold_ok=false`，不进 510 的有效行。

`[TODO]`：`base_url` 与 API key 由人填，走环境变量 `CLOUD_BASE_URL` / `CLOUD_API_KEY`，**不许写进 yaml 或代码**。

**验收**：

```bash
# 1 服务在线
export CLOUD_BASE_URL=http://127.0.0.1:8000
ros2 run auv_control cloud_client_node --ros-args -p cloud_policy:=P1
ros2 topic echo /cloud_status --once     # ok=1 ttft 有值
ros2 topic hz /cloud_request             # 期望 ≈ 10 Hz
# 2 服务离线
export CLOUD_BASE_URL=http://127.0.0.1:9
ros2 topic hz /cmd_vel                   # 期望仍 ≈ 10 Hz
```

**判据**：

- 服务在线时 `/cloud_request` 频率：P1 ≈ 10 Hz、P2 ≈ 1 Hz、P3 随 R 变化且**在 \(R < R_{cloud}\) 的稀疏场景低于 0.1 Hz**；
- 四条 JSON 合法性：合法返回能落成 `/cloud_setpoint`；缺键、多键（含 `depth_set`）、越界、`reason_tag` 非法四种全被拒且不发布，多键单独计 `extra_key`；
- 服务离线 10 分钟：`/cmd_vel` 频率不掉、节点不崩、`timeout` 单调增长；
- `reply_age_ms` 有值且 P1 下明显大于 P2（P1 的队列更深）；
- 三字段合法率：`extra_key /（成功 + 各类失败）` 低于 5%。若高于 5%，先查请求的 `task` 段是不是漏了 `depth_hold_m`，**不许**把未声明键改成静默忽略。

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
  world_name:=auv_underwater spawn_z:=-8.0 enable_controller:=false
# 控制器冒烟：大部分卡改的都是控制器，只跑 false 挡不住回归
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-8.0 enable_controller:=true headless:=true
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
3. 不许在论文里写本单还没跑出来的数。Table I 空着，直到 GATE-2 通过。
4. 不许把三维避障的代码留在仓库里当"以后可能用"。只做水平面。

---

## 10.4 已知测量陷阱：`set_pose` 后的 `/odom` 伪速率（2026-12-07）

**现象**：用 `ign service -s /world/auv_underwater/set_pose` 把机体瞬移到某个姿态后，
紧随其后的那几帧 `/odom` 会报出约 **17.45 rad/s** 的巨大角速度。
10° 的瞬移除以 ~10 ms 的采样间隔正好是 17.45，是个纯粹由采样周期决定的量。

**成因**：`/odom` 由 Gazebo 自带的 `OdometryPublisher`（`auv.xacro:212`）发布，
其 `twist.angular` 来自前后帧位姿的差分，不是物理引擎的真实角速度。
`set_pose` 在一个物理步内改变位姿，差分就把它读成了一个极大的角速度。

**为什么不能只当成日志噪声**：控制器订阅 `/odom`，该伪值直接进入 D 项：

```
tau_x ≈ -kd · 17.45 ≈ -13 N·m  →  饱和到 -5.38 N·m（正常释放为 -0.17 N·m，32 倍）
```

机体因此**真的**吃到一记冲击力矩。事后从拟合窗口里裁掉该帧**无济于事**——物理状态已经改变。

**最危险的性质：随机命中。** 是否采到瞬移帧取决于记录器采样相位：

| 数据集 | 释放首帧 \|p\| | 状态 |
|---|---:|---|
| `logs/t10_roll_decay/`（-40 m） | 0.0141 | 干净 |
| `logs/t10_roll_decay_z8/A_10deg/run1` | 0.0260 | 干净 |
| `logs/t10_roll_decay_z8/A_10deg/run2` | **17.4457** | 污染（RMS 6 倍，ωn 1.062 Hz） |
| `logs/t10d_kd_down/F_decay` 五次 | **17.44–17.45** | 全部污染 |

同一份代码、同一套协议，命中率从 1/3 变到 5/5。它不报错，只是偶尔给出一个看起来正常的坏数。

**规矩**：

1. **不要用 `set_pose` 做任何需要测角速率的扰动。** 需要初始姿态错位时，改用短力矩脉冲
   （`tau_x = T0` 持续 `T_pulse` 后归零），根本不产生瞬移帧。
2. 任何仍在使用 `set_pose` 的脚本，必须记录释放首帧 `|p|` 并断言其物理性
   （10° 释放的物理上限约 `ωn·A ≈ 0.87 rad/s`；建议阈值 2.0 rad/s），
   命中超限即判该次运行无效，不得静默平均。
3. 现有脚本清单：`measure_roll_decay_matrix.py`、`measure_t10_responses.py` 均使用
   `set_pose`。前者已改用脉冲激励；后者负责 GATE-1 的 roll 轴，若重新启用需先补第 2 条断言。

**已受影响的数据**：`logs/t10_roll_decay_z8/` 的 A run2 与 B run1、
`logs/t10d_kd_down/F_decay` 的全部尝试。这些运行不得计入任何均值或判据；
它们的存在正是 2026-12-04 那次判据 4 比值 1.3046（假 FAIL）的来源。

---
