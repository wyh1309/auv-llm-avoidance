# 第四周水下 World 启动与验收命令

更新时间：2026-10-18

## 0. 当前进展摘要

三项都已实测通过：

1. **独立浮力 link 生效。** `V = 0.01224 m³`、浮心 `(0, 0, 0.02)`，
   净正浮力 `+2.3544 N`（重力的 2.00%）。ROV 稳定停在水面平衡位。
   细节见 `独立浮力Link方案当前进展与问题记录.md`。
2. **水动力阻尼接入。** 无阻尼时水面振荡峰峰值 0.0151 m 且不收敛，
   加阻尼后降到 0.0037 m、无漂移。
3. **推力竞态修复。** 原先 `thrust_to_wrench` 每周期「先 clear 再发 wrench」，
   实测只有约 1% 指令力生效（0.049 m/s，理论 0.572 m/s）。
   修复后达 0.564 m/s，30 s 前进 15.8 m。
   细节见 `../week3/fortress_thrust_loop_progress.md`。

水面前进期间 z 始终在 `[0.9809, 0.9966]`，**不需要定深控制器**——
2% 正浮力正好把 ROV 按在水面平衡位上。

## 1. 构建

```bash
cd ~/auv_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select auv_description auv_control
source install/setup.bash
```

`--symlink-install` 下 xacro、world、launch 的改动立即生效，
只有改了 `auv_control` 的 C++ 才需要重新 build。

## 2. 启动水下 World

```bash
cd ~/auv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# 带界面
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater

# 无界面（验收用）
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater headless:=true
```

### 为什么命令比上一版短了很多

旧版必须同时传 `world_name`、`world_file`、`gz_args`，而且 `world_file`
要写绝对路径。这里有个坑：launch 文件里 `world_name` 和 `world_file`
原本是两个独立参数，`world_name` 只影响话题名，所以**只传
`world_name:=auv_underwater` 时实际加载的仍是默认的 `auv_empty.sdf`**
（零重力、无浮力插件），很容易误判。

现在 `world_file` 由 `world_name` 推导，并新增了 `headless` 参数。
不需要 `ROS_LOG_DIR`，不需要任何 `/tmp` 或绝对 `install/` 路径——
旧版文档里那些都是调试残留。

## 3. 检查 World 和节点

```bash
ros2 node list
ros2 topic list -t | grep -E '/cmd_vel|/thruster_[1-8]/thrust'
ign topic -l | grep -E '/world/auv_underwater/(pose/info|wrench/persistent|wrench/clear)'
```

确认浮力 link 在运行时真实存在（没有被 urdf2sdf 合并进 `base_link`）：

```bash
ign model -m auv | grep -E 'Name:|Mass'
```

预期输出含 `base_link`（11.99 kg）、`buoyancy_link`（0.01 kg）、
`joint_buoyancy`。两者相加为整机 12.00 kg，8 个推进器已被 lump 进
`base_link`（10.47 + 8×0.19 = 11.99）。

确认重力与浮力插件配置：

```bash
grep -nE 'gravity|Buoyancy|graded_buoyancy|enable' \
  src/auv_description/worlds/auv_underwater.sdf
```

预期 `<enable>auv::buoyancy_link</enable>`。
**不要**改成 `<enable>auv</enable>`——那样会把本体和 8 个推进器的
碰撞体一起计入排水体积，总计 0.0349 m³，浮力变成重力的 2.91 倍。

## 4. 验收项 A：浮起并稳定在水面

ROV spawn 在 `z = 1.0`，水面 visual 在 `z = 1.2`。
不发任何推力，只看它能否自己稳住：

```bash
ign topic -e -t /world/auv_underwater/pose/info
```

实测（30 s）：

```text
z 区间                 [0.9826, 0.9953]
净漂移                 +0.000555 m / 30 s
竖直加速度拟合         +0.0000 m/s^2      （自由落体为 -9.81）
后段峰峰值             0.0037 m           （无阻尼基线 0.0151 m）
```

通过条件：z 稳定在 0.98~1.00 之间，不持续下沉也不飞出水面。
若看到 z 单调下降到 -10 以下，说明浮力没生效，先查第 3 节的
`<enable>` 配置。

## 5. 验收项 B：水面前进

终端 B：

```bash
cd ~/auv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

终端 C：

```bash
ros2 topic echo /thruster_1/thrust
ign topic -e -t /world/auv_underwater/wrench/persistent
ign topic -e -t /world/auv_underwater/pose/info
```

实测（30 s，`linear.x = 0.1` 对应纵向合力约 4.94 N）：

```text
稳态速度               0.5640 m/s      理论 sqrt(4.94/15.3) = 0.5717
30 s 位移              15.80 m
z 区间                 [0.9809, 0.9966]   全程待在水面
wrench 发布数          1 条（clear 2 条）
thruster_1 推力        1.7678 N
```

与理论值差约 1.3%。四个 45° 水平推进器合成：
`4 × 1.7678 × cos45° = 5.0 N`。

**wrench 发布数必须是个位数。** 如果看到每秒几十条，说明按机体系
判断是否重发的门限失效了，推力会被 clear 竞态吃掉约 99%——
这正是修复前的症状（稳态只有 0.049 m/s）。

## 6. 验收项 C：停止后清除

先在终端 C 启动监听：

```bash
ign topic -e -t /world/auv_underwater/wrench/clear
```

保持监听运行，然后在终端 B 按 `Ctrl-C` 停止 `/cmd_vel`。
等待约 `0.5 s`，应收到：

```text
name: "auv"
type: MODEL
```

不要在停止推力后才启动监听，Ignition Transport 不回放历史消息。

实测（开 12 s 后停止，再观察 14 s）：

```text
峰值速度               0.5733 m/s
末段速度               0.0566 m/s      持续衰减
```

通过条件：停止后速度单调衰减，不是维持匀速、也不是继续加速。
衰减曲线应符合纯二次阻尼滑行（`1/v` 对 t 线性，实测 R² = 0.99992）。

这一项是**回归检查**：修复竞态时把 clear 和 wrench 拆到了两个定时周期，
引入了一个 `clear_pending_` 状态机，有可能让超时清除失效。
已验证没问题，但以后改动 `publish_wrench` 必须重跑这一项。

## 7. 验收项 D：姿态自稳（可选）

浮心高于质心则横滚受扰后应自行回正。质心 z ≈ `+0.00065 m`，
浮心 `+0.02 m`，力臂约 `0.0194 m`。

令 ROV 完全浸没、初始横滚 0.5 rad 释放，实测：

```text
|roll| 初始 0.08258 rad -> 末值 0.00100 rad -> 后段均值 0.00410
```

0.5 rad 的扰动在 1 s 内被纠正。这一项需要改 spawn 姿态，
不在常规 launch 流程里，作为浮心位置的旁证记录。

## 8. 退出与残留进程检查

关闭 launch 后检查：

```bash
ps -ef | grep -E 'ign gazebo|gz sim|thrust_to_wrench|thruster_allocator|parameter_bridge' | grep -v grep
```

该命令无输出时，才启动下一次仿真，避免多个 Gazebo 实例污染验收结果。

有残留时逐个清理：

```bash
pkill -f 'ign gazebo'
pkill -f thrust_to_wrench
pkill -f thruster_allocator
pkill -f parameter_bridge
pkill -f robot_state_publisher
```

退出顺序：先在终端 B 按 `Ctrl-C` 停止 `/cmd_vel`，等至少 0.5 s
让转换节点清除 persistent wrench，再关 launch。

## 9. 已知限制

1. **阻尼系数是工程估算**，按投影面积 `0.5 ρ Cd A` 算的，
   不是 CFD 或拖曳水池实测值。稳态速度与简化预测差约 1~6%。
2. **附加质量必须取小值**（约为排水质量 12.24 kg 的 10%）。
   gz-sim6 以显式方式施加附加质量，取到接近本体质量（11.99 kg）时
   状态发散为 NaN，触发 ODE 的 AABB 检查导致 server abort。
   已验证 `yDotV`/`zDotW = -12.0` 必然崩溃，`-1.2` 稳定。
3. **浮力圆柱径向余量只有 1 mm**。改本体碰撞半径或浮心高度时，
   必须重新核对 `buoy_z + buoy_radius < collision_radius`。
4. **整机惯量未做平行轴修正**。`buoyancy_link` 只有 0.01 kg，影响很小。
5. **姿态反馈用的是 Gazebo 真值**（`/world/.../pose/info`），
   不是 IMU 或深度计。这是仿真里的「作弊」，做状态估计时要替换。
6. **没有定深/定姿控制器**。目前靠 2% 正浮力被动停在水面，
   一旦要下潜到指定深度就必须加闭环。
7. **`wrench/clear` 是全局的**。`EntityWrench` 消息没有来源标识，
   clear 会清掉该 model 上的**所有** wrench，不只是本节点发的。
   一旦接入第二个力源（水流扰动、脐带缆、鲁棒性测试注入的扰动力），
   `thrust_to_wrench` 每次变推力都会把它一起抹掉。

## 10. 后续方向

优先级从高到低：

1. **定深/定姿闭环** —— 当前完全没有反馈控制，这是最基础的缺口。
2. **传感器接入**（IMU、深度计）—— 替掉第 9 节第 5 条的真值作弊，
   闭环才有意义。
3. **水动力系数标定** —— 用实测或 CFD 替换估算值。
4. **官方 `Thruster` 插件迁移** —— 环境里确实有
   `libignition-gazebo6-thruster-system.so`。它按螺旋桨接收推力指令、
   内部每步施力，是 set 语义，能绕开第 9 节第 7 条的 clear 全局性问题，
   并省掉手搓的整条 wrench 链路。
   但现有 `thrust_to_wrench` 已验证可用（0.564 m/s，理论 0.572），
   这属于重构而非修 bug，**放在上面三项之后做**。
