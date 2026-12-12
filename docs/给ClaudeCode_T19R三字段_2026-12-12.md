# 给 Claude Code 的改动单：T19R 响应收成三字段（2026-12-12）

仓库 `git@github.com:wyh1309/graduation_project.git`，分支 `main`，起始 HEAD `d6d26bd`。先 `git pull --rebase`。

**这一单只做一件事：把 `depth_set` 从 T19R 的响应 schema 里删掉。** 场景世界、深度统一、命令语义都已在 `8fce35b`…`d6d26bd` 里做完，**不要重做**。

## 0 为什么

`depth_set` 是响应里唯一一个客户端没有执行通道的字段：`/cloud_setpoint` 只发水平两个分量，深度由 `desired_z = -8.0` 持有。输出 schema 声明的是**权限**而不是状态，留一个永不执行的字段，等于给模型一个它没有的权限，论文里还得多解释一句"保留但不执行"。

深度已经在 `3c5003b` 统一到 −8.0（`controller.yaml`、四张卡、`scenario_table.md` 都改了）。这一单只负责把接口收干净。

## 1 改 `docs/Codex任务单_PID收尾与二维避障/part-08-风险门控与提交规范.md` §9

### 1.1 请求 schema（现第 193–201 行）

`task` 加一个键 `depth_hold_m`，示例改成：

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

`history` 那一句后面补：

> `depth_hold_m` 是**输入侧约束**：告诉模型深度由艇载回路保持在 −8.0 m、不要提深度建议。它不是输出权限。

### 1.2 响应 schema（现第 205–213 行整段替换）

> **响应 schema**（严格三字段，多一个少一个都判失败）：
>
> ```json
> {"surge_vel": 0.28, "yaw_rate": 0.05, "reason_tag": "slow_down"}
> ```
>
> - `surge_vel ∈ [0, 0.30]`、`yaw_rate ∈ [-0.30, 0.30]`，出界即钳位并记一次 `clip`；
> - `reason_tag` 只能是 `nominal` / `slow_down` / `yield` / `hold` 四个值之一，不在集合内判失败；
> - **出现 `depth_set` 或任何未声明的键**：整条判失败、不发布，单独累加 `extra_key`。它与网络失败分开计，因为它反映的是模型不守接口，不是链路问题；
> - 解析失败、超时、HTTP 非 200 一律**不发布 `/cloud_setpoint`**，本地 L1 继续跑，不是"发一个零速度"。

### 1.3 `/cloud_status` 扩一位（现第 189 行）

数组从五位改成六位，末尾加 `[5] extra_key`（累计被拒的额外键回复数），表格说明同步改。

### 1.4 "四件必做" → "五件必做"

新增第 5 条：

> 5. **深度不由云端改**：`/cloud_setpoint.linear.z` 恒为 0；深度由 `desired_z = -8.0` 持有；记录器每拍算 `|z + 8.0|` 取最大值，超过 `depth_tol_m` 就把该 episode 标 `depth_hold_ok=false`，不进 510 的有效行。

### 1.5 判据（现第 240 行替换 + 末尾加一条）

> - 四条 JSON 合法性：合法返回能落成 `/cloud_setpoint`；缺键、多键（含 `depth_set`）、越界、`reason_tag` 非法四种全被拒且不发布，多键单独计 `extra_key`；

末尾加：

> - 三字段合法率：`extra_key /（成功 + 各类失败）` 低于 5%。若高于 5%，先查请求的 `task` 段是不是漏了 `depth_hold_m`，**不许**把未声明键改成静默忽略。

## 2 连带三处

1. `src/auv_control/config/avoidance.yaml` 在 `cloud_timeout_s` 一组后面加两行：

```yaml
depth_hold_m: -8.0    # scene depth held by the onboard loop; the client never actuates z
depth_tol_m: 0.15     # max allowed |z - depth_hold_m|; breaches mark the episode invalid
```

2. part-08 现第 95 行的 Table I 列清单末尾追加两个**诊断列**（论文 Table I 仍只印前十列）：

```text
CR, d_min, SR, L, T, E_cmd, N_switch, N_cloud, RMSE, SAT, depth_off_m, depth_hold_ok
```

`depth_off_m` 是每拍 `|z + 8.0|` 的最大值，`depth_hold_ok` 是布尔，都从 `/odom` 的 `pose.position.z` 算，不新增订阅。

3. 改完后 `git grep -n depth_set -- docs src` 必须 **0 命中**（包括 §9 里那句 `depth_set ∈ [-8, 0]` 的旧钳位条款）。

## 3 不要做的

- **不要重建场景**：`worlds/auv_scene_obstacle.sdf`（柱 r 0.15、长 1.2、pose `1.5 0 -7.87`）与 `worlds/auv_scene_channel.sdf`（墙 6×0.2×1.2、`pose 3.0 ±0.7 -7.87`）已在 `d6d26bd` 里，几何正确。
- **不要改 `docs/week8/scenario_table.md`**：它已经写了扫描面 `spawn_z + 0.13`、墙中心 `±0.7` 与内表面 `±0.6` 的区别、以及 `d_front ≈ 1.42 m` 的核对，内容是对的。
- 不要碰 `iros_template/`（不在本仓库）。
- 不要 `git add -A`（`docs/week10/` 与 `docs/第二章公式修订.md` 是本地排除项）。
- 不装新依赖；不改任何判据数值。

## 4 提交与验收

一个 commit：`feat: drop depth_set from the T19R response schema`（信息里不用逗号）。

验收三条：

```bash
git grep -n depth_set -- docs src     # 期望 0 命中
colcon build                          # 期望干净
grep -n 'depth_hold_m' src/auv_control/config/avoidance.yaml   # 期望有 -8.0
```

> 论文侧已同步：`iros_template` 的 `f1d8ce1` 已把正文的 schema 改成三字段
> `(surge_vel, yaw_rate, reason_tag)` 并删掉“深度目标”，不要再动论文。

`cloud_client_node.py` 这一单**不用写**（T19R 实现另派）。如果它在别的分支已经存在，只需保证实现与三字段一致：`/cloud_setpoint.linear.z` 恒 0，多键计 `extra_key` 不发布。

## 5 交回时给三样

1. 改动文件清单与 diff 行数；
2. `git grep depth_set` 的结果（应为空）；
3. commit sha。
