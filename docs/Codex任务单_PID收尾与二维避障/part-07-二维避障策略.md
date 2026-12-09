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

2. 策略用 pluginlib 或工厂注册，`policy_id` 由参数选（1..5）。
3. 骨架负责：scan 极坐标转最近点、`d_min` 计算、安全钳位、发布。
4. 五个策略类先全部返回零，只有骨架能跑。

**三项参数已定（2026-12-08）**：`v_max = 0.30 m/s`，`w_max = 0.30 rad/s`，
`d_safe = 1.30 m`。`w_max` 的依据是 T10d 的水平面验证包络
（M1/M2/M3 均在 `|wz| ≤ 0.3` 下通过）；超过 0.3 是在未测区间里下发指令，
不得为了演示效果调高。`v_max = 0.30 m/s`，依据是 T10c/T10d 已验证的水平速度与操纵包络。
`d_safe = 1.30 m`，依据是弱侧实测 `r=0.205 rad/s` 对应回转半径约 `1.46 m`：
在 `v=0.3 m/s` 下，横向偏移近似 `s^2/(2R)`；`s=1.0 m` 约 `0.34 m`，刚好用完
障碍表面到艇体半宽所需的 `0.15+0.19=0.34 m` 净空，而 `s=1.3 m` 约 `0.58 m`，
留有约 `0.24 m` 余量。`/scan` 的 `d_min` 已是到障碍表面的距离，不再叠加障碍半径。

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
  world_name:=auv_underwater spawn_z:=-3.0 enable_controller:=true
ros2 run auv_control auv_local_avoider --ros-args -p policy_id:=1
ros2 topic hz /avoidance_state        # 期望 ≈ 10 Hz
ros2 topic echo /avoidance_state --once
```

**判据**：`/avoidance_state` 10 Hz ± 1；`d_min` 在空世界时为量程上限；`mode` 恒为 0；`/cmd_vel` 等于 `/goal_cmd_vel`（策略全零，不干预）。

---

### T12 APF 三档（B1/B2/B3，一个节点三个开关）[2026-12-08 合并原 T12/T12b/T13]

**为什么合并**：三档只差两个布尔项，原先拆三张卡等于三套 launch、三份参数读取、三次回归，重复劳动比算法本身贵。合并后消融仍然干净：B1 两个开关全关，B2 只开 `approach_term`，B3 再开 `gnron`。

**目的**：一条实现路径产出 B1/B2/B3 三档，作为多方法对比的基线组。

**改动**：实现 `ApfPolicy`，参数 `approach_term: false|true`、`gnron: false|true`，`policy_id` 1/2/3 分别映射 (off,off)/(on,off)/(on,on)。

- 引力朝目标，斥力 `k_r(1/d − 1/d0)`，`d < d0` 时生效；
- `approach_term` 打开时，把沿视线的接近速度 `v_r·u_los` 计入斥力，迎面提前加大、远离减弱；
- `gnron` 打开时，目标附近的斥力按 `distance_to_goal` 缩放；
- 三档共用同一份 yaml 与同一套回归，只切开关。

`[TODO]`：`k_r`、`d0`、`k_a`、接近项权重、GNRON 缩放指数由人定。

**验收**（场景用 T10b 的 `auv_scene_obstacle`，另加 `auv_scene_channel`）：单障碍正前方 1.5 m，目标在障碍后方 3 m。

**判据**：

- B1 能绕过单障碍并到达目标 1 m 内；B1/B2 在窄通道允许失败，但要记录失败形态（停滞点坐标、`d_min`）。
- B2 的 `d_min` 不低于 B1；其余表现应与 B1 接近。若 B2 明显改变静态场景表现，说明这一项实现超范围了，回头查有没有顺手把 GNRON 也加进去。
- B3 与 B2 对比，`d_min` 不减、成功率不低于 B2；窄通道 B3 必须能通过而 B1/B2 不能——这是 GNRON 存在的理由，做不到说明实现不对。

**判据前提（2026-12-08 核对，尚未定死）**：通道现宽 1.2 m，半宽 0.6 m，机体碰撞半径 0.12 m，壁距 0.48 m。只要 `d_safe ≤ 0.48 m`，通道内 R 恒为 0、B1 不会被困，最后一条判据永远不成立。开卡前必须先把通道宽度与 `d_safe` 绑定（0.7–0.8 m 或错位双墙），否则本卡实际只验单障碍、不验 GNRON。

---

### T12b APF 加动态接近项（B2）[已合并至 T12，2026-12-08]

内容与判据并入 T12 的 `approach_term` 开关，原独立卡不再执行。原卡判据"B2 的 `d_min` 不低于 B1；其余表现应与 B1 接近"保留在 T12 中。

---

### T13 改进 APF（B3：只加 GNRON）[已合并至 T12，2026-12-08]

内容与判据并入 T12 的 `gnron` 开关，原独立卡不再执行。原卡判据"B3 与 B2 对比，`d_min` 不减、成功率不低于 B2"保留在 T12 中，窄通道那条另受 T12 末尾的判据前提约束。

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
