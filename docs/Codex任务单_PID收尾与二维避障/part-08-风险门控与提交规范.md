### T15 风险门控（B5）

**目的**：论文的核心方法。用单一风险评分 \(R(t)\) 决定三件事：云端是否放行、是否降速、动障时是否切 B4。**门控不决定"要不要避障"**——B3 全程在跑，安全不依赖门控。

**为什么改口径（2026-12-08）**：旧口径把 cruise 定义成"完全不避障"，于是 \(R_{lo}\) 与 \(R_{hi}\) 之间是盲区：离墙 0.6 m 却按纯跟踪跑。而且旧口径要求"1.2 m 通道保持 cruise"，与"触发要来得及"互斥：\(R_{hi}>0.538w_d\) 时触发点 \(d<0.6\) m，0.3 m/s 只剩 1.6 s，弱侧横移 0.111 m，绕不开 0.27 m。两条不能同时成立，所以安全交给常开的 B3，R 只做调度。

**改动**：

1. 计算 R，三项**逐项饱和到 1**：

```text
R = w_d · min(1, [1 − d_min/d_safe]+)
  + w_v · min(1, [v_r · u_los]+ / v_ref)
  + w_e · min(1, [|e| − σ]+ / e_ref)
```

逐项饱和是为了防止某一项单独穿过整条滞回带（\(w_e\) 满量程 0.05 < 半带 0.055），也让 \(w_v=0.05\) 的反馈环增益被压住。

2. 三档调度（不是三态避障）：

| 条件 | 云端 | 速度 | B4 |
|---|---|---|---|
| \(R < R_{cloud}\) | 放行 | \(v_{\max}\) | 仅动障触发 |
| \(R_{cloud} \le R \le R_{hi}\) | 拒绝 | \(v_{\max}\) | 仅动障触发 |
| \(R > R_{hi}\) | 拒绝 | \(v_{slow}\) | 仅动障触发 |

B3 在所有档位都跑。`/avoidance_state.mode` 只记录调度档（0=nominal，1=slow），不再表示"有没有避障"。

3. 滞回与 dwell：进 slow 档要 \(R>R_{hi}\) 持续 `tau_dwell`，回 nominal 要 \(R<R_{lo}\) 持续 `tau_dwell`。**双向都要 dwell**，单靠带宽挡不住持续数秒的转向误差。

4. \(\sigma(t)=\sigma_b(t)(1+\kappa R)\)，\(\sigma_b(t)=\sigma_0 e^{-\gamma t}\)。R 与 σ 循环依赖，统一用**上一拍的 R** 计算本拍的 σ，上一拍不存在时 R 取 0。

5. `N_switch` 累计模式切换（进入与退出都计）；`N_cloud` 累计 `/cloud_admit` 上升沿。

`[TODO]`：`tau_dwell`、`κ`、`σ0`、`γ` 由人定；`σ0` 按航向误差的量级取（建议 0.05 rad 起）。

**验收**（不需要真实避障，先验门控逻辑）：

```bash
# 写成 ament_add_gtest 目标，不是 ros2 run 的裸可执行
colcon test --packages-select auv_control --ctest-args -R risk_gate
```

`CMakeLists.txt` 里加 `ament_add_gtest(test_risk_gate test/test_risk_gate.cpp)` 并配好 `ament_target_dependencies`。现在 `CMakeLists.txt` 一个测试目标都没有，也没有 `ament_lint_auto`，要一并补上。

**判据**：

- 喂**完整 R**（三项合成），不是只喂距离项。
- R 在 \(R_{lo}\) 与 \(R_{hi}\) 之间抖动（幅度小于带宽），`mode` 不切换，`N_switch` 不增。
- R > \(R_{hi}\) 但持续 < `tau_dwell`，不切换；持续 ≥ `tau_dwell`，只切换一次；回 nominal 同样要 dwell。
- 边界用 \(R_{hi}\pm0.01\) 断言：\(d=0.689\) 对应 \(R=0.47\)，规则是严格大于，不能用恰好等于的点。
- R < \(R_{cloud}\) 时 `/cloud_admit` 为真，否则为假；slow 档内恒为假。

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
  world_name:=auv_underwater scenario:=moving spawn_z:=-3.0
```

**判据**：三个世界都能通过 `scenario` 参数起；移动场景下障碍位置随时间变化（`ign topic -e` 或 `/scan` 序列能看出）；`tc netem` 三档条件能在 `channel` 场景上正确施加（用一次 ping 或 `/scan` 时间戳间隔核对实际时延），且 CSV 场景列与施加条件一致；场景参数与 `docs/week8/scenario_table.md` 完整版一致。

---

### T18 指标记录与跑批（2026-12-08 合并原 T17/T18）

**为什么合并**：记录器与跑批共用同一套 episode 启停、同一个结果目录、同一份场景参数。拆两张卡会各自实现一遍启动与落盘，再花时间对齐两份实现，合并成"单次运行脚本 + 循环脚本"两层。

**目的**：Table I 的十列全部要有来源，不能事后补；跑批只负责循环与落盘。

**改动（单次运行）**：新增 `auv_control/scripts/run_experiment.py`，订阅 `/odom`、`/scan`、`/avoidance_state`、`/cmd_wrench_applied`，一次运行输出一行汇总 + 一份轨迹 CSV：

```text
CR, d_min, SR, L, T, E_cmd, N_switch, N_cloud, RMSE, SAT
```

十个量的定义写进脚本头部注释，与论文 Section V.A 逐字对应。`E = Σ f_i² Δt` 取 `thruster_i/thrust`，但这个话题是分配器发出去的、在 Thruster 插件 `max_thrust_cmd` 钳位之前，**它本身就是指令值**，仿真里没有施加后的推力回读。所以指标命名为 `E_cmd`，论文里也写 `E_cmd`，不要写"实际推力"。若要发钳位后的量，需要改插件侧，本单不做。

`[TODO]`：`N_cloud` 由 `/cloud_admit` 的上升沿计数（T19 已作废，不再改为真实请求数），换实现时不要改列名。

**验收（单次）**：单次运行产出 1 行 CSV + 1 份轨迹 CSV。

**判据（单次）**：每个指标都有非 NaN 值；`L` 与轨迹积分一致（误差 < 2%）；`E` 在悬停时为正值（推进器在抵消浮力）。

---

#### T18 跑批层：固定场景全消融 + 随机布局泛化 + netem 敏感性

**目的**：填满论文两张表。固定场景负责 B1–B5 的干净消融，随机布局负责泛化成功率，netem 负责云端链路的敏感性。

**改动**：`scripts/run_matrix.sh` 循环调用 `run_experiment.py`，分三批：

| 批次 | 配置 | 条件 | 重复 | 行数 |
|---|---|---|---|---|
| A 固定场景 | B1–B5 | sparse / channel / moving | 5 | 5×3×5 = 75 |
| B 随机布局 | B0 / B1 / B3 / B5 | 30 个布局（8/16/24 障碍各 10） | 3 | 4×30×3 = 360 |
| C netem | B5 | 5 个稀疏布局（8 障碍档 seed 0–4）× 300 ms / 1000 ms / 2% 丢包 | 3 | 1×5×3×3 = 45 |

合计 480 行 + 表头。B0 的 90 次是执行段真跑，不能省。

**布局生成（新增 `scripts/gen_layouts.py`）**：10×10 m 场，0.3 m 圆柱，障碍数 8/16/24 各 10 个布局，固定 seed。生成后必须过可达性检查：按 \(0.12+0.05\) m 膨胀的栅格上 A\* 能找到 start→goal 才入库，否则重采样；start 与 goal 各留 1 m 净空。SDF 写进 `worlds/layouts/`，参数与 seed 写进 `scenario_table.md`。

**重复次数与随机源**：仿真本身确定性，A 批重复 5 次、B/C 批 3 次，靠注入扰动让重复有意义：

1. 每次运行扰动初始位姿：位置 ±0.1 m（x/y/z 独立均匀）、姿态 ±2°（roll/pitch/yaw 独立）。
2. 种子按 `seed = base_seed ^ (run_index × 0x9E3779B1) ^ layout_seed` 派生，每个（配置，条件，run）唯一。**禁止用同一组固定种子**。
3. IMU 噪声必须真的开着（σ 0.01）；伪 DVL 的 σ_v 与伪 UGPS 的 σ_p 同样必须开着；跑批前确认 `velocity_source: dvl`，不要停在 `odom` 真值档。噪声关掉时方差会偏小，论文要写明。

`[TODO]`：`base_seed` 的取值由人定，写进 `run_matrix.sh` 的参数，不要硬编码在循环里。

**验收**：

```bash
bash src/auv_control/scripts/run_matrix.sh
wc -l results/matrix_*.csv    # 期望 480 行 + 表头
```

**判据**：

- 行数 assert 480，无 NaN，无中断；**RTF/掉帧复测（T8）从建议改为必须**——480 次规模下掉帧会污染全部指标。
- A 批：B2−B1 在静态场景的 `d_min/SR` 无显著差异（这两档只差接近项）；B5−B3 的差异只出现在 `N_cloud` 与 `T`。
- B 批：B3 成功率高于 B1 并给 95% 置信区间；B5 成功率不低于 B3；`N_cloud` 在 8 障碍档 >0、在 24 障碍档接近 0。
- B0 只作 upper bound：报告 `L/T/E` 的下界，不声称本文方法优于它；曲率不可行的布局记 `infeasible`，不计入均值。
- C 批：`T` 随延迟单调增，`SR` 不降；出现 NaN 即整批失败。

`[GATE-2]`：全部通过才允许把数字填进论文 Table I。

---

## 9 阶段 G（2026-12-08 删除，不进关键路径）

### T19 LLM bridge 与 JSON schema [已作废 2026-12-08]

**作废理由**：不进本单。JSON 合法性由云端服务侧的 serving 实验（E2）验证，不需要一个 ROS 节点做中转；`N_cloud` 继续由 `/cloud_admit` 上升沿计数，不再改为真实请求数。以下原卡内容仅作存档，不要再实现。

**原目的**：论文 Section III.D 的"自然语言指令 → 结构化控制块"。**优先级最低**，阶段 F 没跑通不要碰。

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
