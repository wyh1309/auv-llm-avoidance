# 给 Claude Code 的改动单：T19R 收成三字段 + 深度钉死 + T10b 场景补齐

仓库 `git@github.com:wyh1309/graduation_project.git`，分支 `main`，起始 HEAD `90a877c`。先 `git pull --rebase`。
`iros_template/` 不在本仓库，**不要碰**。本轮只改控制侧与任务单。

## 0 为什么这么改（先读，别按旧卡执行）

`depth_set` 是 T19R 响应里唯一一个客户端没有执行通道的字段：`/cloud_setpoint` 只发水平两个分量，z 由 `desired_z` 持有。输出 schema 声明的是**权限**，不是状态，留着它就等于给模型一个不该有的权限，论文里还要多解释一句"保留但不执行"，是自我削弱。

同时深度必须钉三处：`spawn_z`、`desired_z`、以及请求里的 `task.depth_hold_m`。原因不是洁癖——`controller.yaml` 的 `desired_z` 默认是 −2.0，避障跑批若用默认值，AUV 会从 −3 爬到 −2，扫描面到 −1.87，越过 1.2 m 障碍柱的顶端（−2.27），`d_min` 中途跳成哨兵 10，整条 episode 作废而没人发现。

拆三个 commit：

1. `feat: drop depth_set from the T19R response schema`
2. `feat: add the T10b obstacle and channel scenes`
3. `docs: record the scenario depth pairing`

commit 信息不用逗号，需要并列用空格或分号。

## 1 commit 1：schema 收三字段

### 1.1 `docs/Codex任务单_PID收尾与二维避障/part-08-风险门控与提交规范.md` §9

**把请求 schema 的 JSON 块（现第 193–201 行）替换成：**

```json
{
  "task":   {"goal_speed": 0.30, "goal_heading_deg": 12.0, "mode": "track",
             "depth_hold_m": -3.0},
  "state":  {"d_min": 0.94, "d_front": 2.10, "R": 0.31,
             "v_body": [0.30, 0.02, 0.0], "yaw_deg": 12.0, "speed_tier": 0},
  "history": [{"R": 0.28, "action": "nominal", "age_s": 0.2},
              {"R": 0.30, "action": "slow", "age_s": 0.4}]
}
```

在 `history` 那一句后面补一段：

> `depth_hold_m` 是**输入侧约束**：告诉模型深度由艇载回路保持、不要提深度建议。它不是输出权限，模型没有任何渠道改深度。

**把响应 schema 整段（现第 205–213 行）替换成：**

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

`/cloud_status` 的数组从五位扩到六位，末尾加 `[5] extra_key`（累计被拒的额外键回复数）。表格里的说明同步改。

**"四件必做"改成"五件必做"，新增第 5 条：**

> 5. **深度不由云端改**：`/cloud_setpoint.linear.z` 恒为 0；深度由 `desired_z` 持有，跑批固定 −3.0；记录器每拍算 `|z + 3.0|` 并取最大值，超过 `depth_tol_m` 就把该 episode 标 `depth_hold_ok=false`。

**验收判据第二条（现第 240 行）替换成：**

> - 四条 JSON 合法性：合法返回能落成 `/cloud_setpoint`；缺键、多键（含 `depth_set`）、越界、`reason_tag` 非法四种全被拒且不发布；`extra_key` 只在这四类里的"多键"上增长。

**判据末尾加一条：**

> - 三字段合法率：`extra_key /（成功 + 各类失败）` 低于 5%。若高于 5%，先查请求的 `task` 段是不是漏了 `depth_hold_m`，**不许**把"未知键"改成静默忽略。

### 1.2 `src/auv_control/config/avoidance.yaml`

在 `cloud_timeout_s` 那一组后面加两行：

```yaml
depth_hold_m: -3.0    # scene depth held by the onboard loop; the client never actuates z
depth_tol_m: 0.15     # max allowed |z - depth_hold_m|; breaches mark the episode invalid
```

### 1.3 Table I 的列清单（part-08 现第 95 行）

`CR, d_min, SR, L, T, E_cmd, N_switch, N_cloud, RMSE, SAT` 后面追加两列：

```text
CR, d_min, SR, L, T, E_cmd, N_switch, N_cloud, RMSE, SAT, depth_off_m, depth_hold_ok
```

加一句说明：这两列是诊断列，论文 Table I 仍只印前十列；`depth_off_m` 是每拍 `|z + 3.0|` 的最大值，`depth_hold_ok` 是布尔。记录器从 `/odom` 的 `pose.position.z` 算，不新增订阅。

## 2 commit 2：T10b 两个世界

新增 `src/auv_description/worlds/auv_scene_obstacle.sdf` 与 `auv_scene_channel.sdf`。`CMakeLists.txt` 已经 `install(DIRECTORY ... worlds ...)`，**不要改 CMake**。

两个文件都按这个骨架来：

- **整段复制 `auv_underwater.sdf`** 的 `<gravity>`、`<physics>`、五个 plugin（`Physics` / `UserCommands` / `SceneBroadcaster` / `Imu` / `Sensors`）与 **`Buoyancy`**（含 `<enable>auv::buoyancy_link</enable>` 与 `above_depth 1.2`）。少了 Buoyancy，AUV 会直接沉底，测出来的 `d_min` 全是假的。
- `<world name>` 必须与文件名一致（`auv_scene_obstacle` / `auv_scene_channel`）。launch 用 `world_name` 拼 `worlds/<name>.sdf`，脚本又按 `/world/<name>/stats` 取 RTF，名字不一致就读不到。
- 保留 `water_surface` 与 `light`；**不要**把 `imu_box` 带过来。

**`auv_scene_obstacle.sdf`** 追加一个 static 模型：

```xml
<model name="scene_obstacle">
  <static>true</static>
  <!-- centred on the scan plane of spawn_z=-3.0: base_link z -3.0 plus the
       lidar offset +0.13 m. length 1.2 m spans -3.47..-2.27, so a 0.5 m depth
       mistake loses the target instead of silently passing. -->
  <pose>1.5 0 -2.87 0 0 0</pose>
  <link name="cylinder">
    <collision name="collision">
      <geometry><cylinder><radius>0.15</radius><length>1.2</length></cylinder></geometry>
    </collision>
    <visual name="visual">
      <geometry><cylinder><radius>0.15</radius><length>1.2</length></cylinder></geometry>
    </visual>
  </link>
</model>
```

**`auv_scene_channel.sdf`** 追加两堵 static 墙，内表面正好 ±0.6：

```xml
<model name="channel_wall_left">
  <static>true</static>
  <pose>1.5 0.7 -2.87 0 0 0</pose>
  <link name="wall">
    <collision name="collision">
      <geometry><box><size>6 0.2 1.2</size></box></geometry>
    </collision>
    <visual name="visual">
      <geometry><box><size>6 0.2 1.2</size></box></geometry>
    </visual>
  </link>
</model>
```

右墙同构，`pose` 的 y 取 `-0.7`，模型名 `channel_wall_right`。x 中心取 1.5 是为了让走廊覆盖 x∈[−1.5, 4.5]：AUV 从 x=0 起，前方留 4.5 m 行程，正好到 goal。

同时在 `part-07` 的 T10b 段补一行（**这行是防复发的关键**）：

> 深度配对：`spawn_z=-3.0`、`desired_z=-3.0`、障碍中心 `z=-2.87`（扫描面），柱长 1.2 m。三者必须同时成立；只把障碍照 T8 的 `-z -8.0` spawn，扫描面 −2.87 打不到，`d_min` 停在哨兵 10，而判据会把"空世界等于量程上限"当成通过。

## 3 commit 3：`docs/week8/scenario_table.md` 初版

路径按 part-08 的引用放在 `docs/week8/`，不要另建目录。内容至少包含：

| 项 | 值 |
|---|---|
| 障碍直径 | 0.3 m（r 0.15） |
| 障碍柱长 | 1.2 m |
| 障碍中心 | x 1.5, y 0, z −2.87 |
| 通道净宽 | 1.2 m（墙内表面 y ±0.6） |
| 通道墙尺寸 | 6 × 0.2 × 1.2，x 中心 1.5 |
| `auv_spawn_z` | −3.0 |
| `desired_z` | −3.0 |
| 扫描面 | −2.87（base_link 上 0.13 m） |
| `d_safe` | 1.3 |
| 期望 `d_min`（静止） | 单障碍 1.13 ± 0.05；通道 0.60 ± 0.03 |
| 期望 R（静止） | 单障碍 0.13；通道 0.538 ± 0.02 |

再加一段矩阵映射：A 批三场景（单障碍 / 通道 / 移动）、B 批 30 个随机布局由 `gen_layouts.py --seed 20261225` 预生成 SDF、C 批在通道场景上叠 `tc netem` 三档。

## 4 验收（三条全过才算完）

```bash
# 1 单障碍世界
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_scene_obstacle spawn_z:=-3.0 enable_controller:=false headless:=true
ros2 topic echo /scan --once        # d_min 1.13±0.05  frame_id=horizontal_lidar_sensor

# 2 通道世界
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_scene_channel spawn_z:=-3.0 enable_controller:=false headless:=true
ros2 topic echo /scan --once        # d_min 0.60±0.03

# 3 哨兵必须被抓住
# 把 spawn_z 故意改成 -8.0 再起一次，脚本或人眼必须看到 d_min=10（range_max），
# 并把这次当作"场景没对上"的证据，不许当成通过。
```

两个世界的 `/scan` 里都不许出现 `inf` 当最近距离；若 `min(ranges) >= range_max - 1e-6`，视为场景未命中。

改完 `colcon build` 必须干净。不允许 `git add -A`（`docs/week10/` 与 `docs/第二章公式修订.md` 是本地排除项）；不装新依赖；不改判据数值。

## 5 交回时给三样

1. 两个世界的 `/scan` 实测 `d_min` 与 `frame_id`，加一次 `spawn_z:=-8.0` 的反例读数；
2. `ros2 topic echo /cloud_status --once` 在三字段 schema 下的六位输出；
3. 三个 commit 的 sha。
