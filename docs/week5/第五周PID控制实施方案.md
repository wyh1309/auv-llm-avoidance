# 第五周：定深 / 定姿 PID 控制实施方案

更新时间：2026-10-22
依据：`docs/week3/fortress_thrust_loop_progress.md`、`docs/week4/*`，以及本轮对
`src/auv_control/`、`src/auv_description/` 的代码核查与数值计算。

## 1. 结论摘要

第四周把仿真推到了「浮力、水阻、推力链路都有量化依据」的状态，定深 PID 的物理前提
已经具备。但**不能直接在现有链路上加 PID**：核心判断是，当前施力链路是为「恒定指令」
调通的，而 PID 的输出每个周期都在变，这会触发一条此前没有被测到的退化路径。

三个阻塞问题，必须在整定参数之前解决：

| # | 问题 | 性质 | 证据 |
|---|---|---|---|
| 1 | `thrust_to_wrench` 在指令连续变化时只有约 50% 占空比，并引入 25 Hz 力波纹 | 阻塞 | 代码推导（§2.1），第四周实测数据可反向印证 |
| 2 | 没有任何可用的闭环反馈：world 未加载 Sensors 系统，姿态真值只在节点内部使用 | 阻塞 | `grep` 计数为 0（§2.2） |
| 3 | `/cmd_vel` 名为速度、实为力，与 PID 的力输出语义冲突 | 阻塞 | 第四周文档第六节已识别，至今未改 |

另外两个在设计参数时必须考虑、但不阻塞开工的事实：

- **yaw 是最弱轴。** 单位力矩需要 5.05 N 推力，饱和上限只有 5.544 N·m，
  比 roll（8.016）和 pitch（7.014）都低一个档。这是 45° 推进器指向接近过中心导致的，
  不是参数问题（§8.1）。
- **roll / pitch 已经有被动恢复力矩**（浮心高于质心，`K = 2.3294 N·m/rad`）。
  这两个轴的控制目标是「加阻尼」，不是「建恢复力」，参数设计方式与 yaw 完全不同（§7.4）。

因此本周的推进顺序是**硬性**的：

```text
第 1 步  施力链路改为 set 语义        (§3)   <- 不做这步，后面整定的参数全部作废
第 2 步  状态反馈接入 odometry         (§4)
第 3 步  /cmd_wrench 接口定型          (§5)
第 4 步  PID 控制器实现                (§6)
第 5 步  逐轴整定与验收                (§7, §11, §12)
```

第 1、2 步顺序不能调换到 PID 之后。理由和第四周「先把物理环境做对，再往上加功能」
是同一条：在一个占空比 50%、还会随工作点变化的执行器上整定出来的 Kp/Kd，
等链路修好以后全部失效，等于白调。

## 2. 为什么不能直接加 PID

### 2.1 施力链路在指令连续变化时退化到 50% 占空比

第三周为修「clear 吃掉 wrench」的竞态，把 clear 和 wrench 拆到了**两个定时周期**
（`thrust_to_wrench.cpp:157-171`）。对恒定指令，这个设计是对的，第四周实测
30 s 只发了 1 条 wrench + 2 条 clear，稳态速度 0.564 m/s（理论 0.572）。

但 PID 的输出每个周期都在动。按 `update_rate = 50 Hz` 走一遍状态机：

```text
周期 k    needs_republish() = true  ->  发 clear，置 clear_pending_    力 = 0
周期 k+1  clear_pending_ = true     ->  发 wrench（用 k 时刻的指令）   力 = F
周期 k+2  指令又变了，needs_republish() = true -> 发 clear            力 = 0
周期 k+3  发 wrench                                                   力 = F
```

结果是三条，都直接影响整定：

1. **平均力只有指令的约一半**，等效于在 PID 之后串了一个 0.5 的未知增益；
2. **力以 25 Hz 在 0 和 F 之间方波跳变**，微分项会被这个波纹激励；
3. **这个 0.5 增益不是常数**。PID 收敛后指令变化落到 `kWrenchEpsilon = 1e-3`
   以下，重发停止，占空比回到 100%；而姿态转过 5°（`kOrientationCosHalf`）
   也会强制重发。于是**大误差段增益 0.5、收敛段增益 1.0**，
   机动过程中反复在两个区间之间切换。

一个随工作点在 0.5 和 1.0 之间跳的执行器增益，PID 无法整定出稳定参数。

> 说明：这一条是**代码推导 + 第四周实测数据的反向印证**，不是针对 PID 场景的直接实测。
> 第四周测到的「修复前 1138 条 wrench、稳态只有 0.049 m/s」正是每周期都重发的症状；
> 现在的实现把它改善到了 50%，但没有消除。
> §12 给了直接验证命令（跑 PID 时数 wrench 发布数），**开工第一件事就应该是测掉它**。

### 2.2 没有可用的闭环反馈

```bash
grep -cE 'sensors-system|imu-system' src/auv_description/worlds/auv_underwater.sdf
# -> 0
```

world 只加载了 Physics、UserCommands、SceneBroadcaster、ApplyLinkWrench、Buoyancy。
**Sensors 系统没加载，所以即使在 xacro 里写了 IMU 或 altimeter，也不会有数据。**

目前唯一的状态信息是 `thrust_to_wrench` 自己订阅的 `/world/<world>/pose/info`，
但它：只取 orientation（`thrust_to_wrench.cpp:101-112`）、不出 ROS、不给速度。
PID 的微分项需要速度，所以这条路不能直接用。

### 2.3 `/cmd_vel` 语义冲突

`thruster_allocator` 收到 `/cmd_vel` 后乘固定增益当力发出去
（`thruster_allocator.cpp:83`）。这个问题第四周第六节已经识别并建议改 `/cmd_wrench`，
当时因为「依赖还没做的里程计」而推后。现在里程计要做了，这个改造也就没有理由再推 —
而且 PID 的输出本身就是力，如果继续发 `/cmd_vel`，就变成「力 → 除增益 → 乘增益 → 力」，
中间那个增益纯属多余，还会把饱和判断搞乱。

## 3. 第 1 步：施力链路改为 set 语义

问题的根源是 `ApplyLinkWrench` 的 persistent wrench 是**累加语义**（第三周实测：
1 kg 零重力探针发 1 条得 0.9997 m/s²、发 3 条得 2.6433 m/s²），所以要改力就必须先清，
而清和发无法原子化。只要还用这个接口，50% 占空比就绕不开。

先排除一个看起来像出路的选项：`ApplyLinkWrench` 还监听一个**瞬时** wrench 话题
`/world/<world>/wrench`（`strings` 确认有 "Listening to instantaneous wrench commands in ["）。
它不累加，但只作用**一个仿真步**。本 world `max_step_size = 0.001`，50 Hz 发布
等于 1/20 的占空比，比现在的 50% 更差。**不是出路。**

### 3.1 三个方案

| | 方案 A：官方 `Thruster` 插件 | 方案 B：自写 system 插件 | 方案 C：维持现状 |
|---|---|---|---|
| 语义 | set，引擎内每步施力 | set，引擎内每步施力 | 累加，必须先清 |
| 占空比 | 100% | 100% | ~50%（变化时） |
| 改动量 | 8 套 revolute 关节 + 螺旋桨 link；删 `thrust_to_wrench` | 新建 ~150 行插件；`thrust_to_wrench` 改为只发话题 | 0 |
| 标准性 | 官方做法，答辩好解释 | 非标准，但在引擎内 | 非标准 |
| 顺带解决 | 第四周 §9.7 的 clear 全局性问题 | 同左 | 无 |
| 附加收益 | 螺旋桨可见转动、推力系数建模 | 保留六维 wrench 抽象 | 无 |
| 风险 | 需重做第三/四周推力链路验收 | 自己维护引擎内插件 | PID 无法整定 |

**推荐方案 A。** 理由：
①它是唯一同时解决占空比和 clear 全局性两个问题的标准做法；
②第四周 §10 已经把它列为后续方向第 4 项，环境里插件确实存在；
③答辩时「用官方推进器插件」比「自己发 EntityWrench 并处理竞态」好讲。

**方案 B 作为退路**，触发条件写死：如果 8 套 revolute 关节导致 DART 求解变慢、
或出现新的数值不稳定（参考第四周附加质量导致 server abort 的先例），
立即切 B，不要在 A 上硬耗。B 的好处是完全不动模型几何，风险面小得多。

方案 C 只在「本周时间严重不足、决定先交一个能看的 demo」时用，
且必须在报告里写明整定参数不可信。

### 3.2 方案 A 的具体改法

插件参数与话题已用 `strings` 确认：

```text
参数：joint_name、thrust_coefficient、propeller_diameter、fluid_density、
      velocity_control、max_thrust_cmd、min_thrust_cmd、p_gain、namespace
话题：/model/<namespace>/joint/<joint_name>/cmd_thrust    (ignition.msgs.Double, 单位 N)
硬约束：缺 <joint_name> 直接 "Plugin won't be initialized"；关节必须是 revolute
```

当前 8 个推进器用的都是 `fixed` 关节（`auv.xacro:175-179`），**直接挂插件不会初始化**。

改 `xacro:thruster` 宏，给每个推进器加一个螺旋桨 link 和 revolute 关节。
注意螺旋桨 link 的质量必须取极小，否则 8 个新 link 会再次污染整机惯量
（第四周 §2.1 踩过一次）：

```xml
<xacro:macro name="thruster" params="name xyz axis role visual_rpy">
  <!-- 导流罩 link：保持原样，fixed 连到 base_link -->
  ...原有内容不变...

  <!-- 新增：螺旋桨 link。质量极小，不影响整机惯量 -->
  <link name="${name}_prop">
    <inertial>
      <mass value="1e-5"/>
      <inertia ixx="1e-9" ixy="0" ixz="0" iyy="1e-9" iyz="0" izz="1e-9"/>
    </inertial>
  </link>

  <!-- 新增：revolute 关节，轴向 = 推力方向。Thruster 插件的硬要求 -->
  <joint name="${name}_prop_joint" type="revolute">
    <parent link="${name}"/>
    <child link="${name}_prop"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="${axis}"/>
    <limit effort="100" velocity="1000" lower="-1e16" upper="1e16"/>
    <dynamics damping="0.0" friction="0.0"/>
  </joint>
</xacro:macro>
```

`axis` 参数宏里已经有了（`auv.xacro:151`），目前没被用上，正好接到这里。
**注意把 `0.707` 改成 `0.7071067811865476`** —— 第四周 §7 已经指出这个不一致，
现在 axis 从「注释」变成「真正参与力的方向计算」，精度就有意义了。

8 个插件块加在顶层 `<gazebo>` 里（与 Hydrodynamics 同一个注入点，
第四周已实测该块会被 `urdf2sdf` 保留为 model 级 plugin）：

```xml
<gazebo>
  <plugin filename="ignition-gazebo-thruster-system"
          name="ignition::gazebo::systems::Thruster">
    <namespace>auv</namespace>
    <joint_name>thruster_1_prop_joint</joint_name>
    <thrust_coefficient>0.005</thrust_coefficient>
    <propeller_diameter>0.076</propeller_diameter>
    <fluid_density>1000.0</fluid_density>
    <max_thrust_cmd>30.7</max_thrust_cmd>
    <min_thrust_cmd>-28.0</min_thrust_cmd>
  </plugin>
  <!-- thruster_2..8 同构，垂向四个的 max/min 改 ±16.7 -->
</gazebo>
```

**`thrust_coefficient` 必须标定，不要信上面那个 0.005。** 插件内部是按
推力系数、流体密度、桨径把推力指令换算成螺旋桨转速再施力的，这几个参数的
组合关系决定了「发 10 N 是不是真的得到 10 N」。我没有去读插件源码确认指数约定，
所以这里给的是占位值，**开工时按 §12.1 的单推进器标定实测一遍**：
发 10 N，读稳态速度反推实际推力，不对就改系数重试。标定结果写回文档。

bridge 配置 `gz_thruster_bridge.yaml` 整体重写，方向仍是 `ROS_TO_GZ`，
但话题名换成插件的命名空间形式：

```yaml
- ros_topic_name: "/thruster_1/thrust"
  gz_topic_name: "/model/auv/joint/thruster_1_prop_joint/cmd_thrust"
  ros_type_name: "std_msgs/msg/Float64"
  gz_type_name: "ignition.msgs.Double"
  direction: ROS_TO_GZ
# thruster_2..8 同构
```

ROS 侧话题名保持 `/thruster_N/thrust` 不变，这样 `thruster_allocator`
一行都不用改，现有的测试脚本和 `ros2 topic echo` 习惯也都还能用。

改完以后删掉：

- `src/auv_control/src/thrust_to_wrench.cpp`（整个文件）
- `CMakeLists.txt` 里的 `thrust_to_wrench` target 和
  `ignition-msgs8` / `ignition-transport11` 依赖
- launch 里的 `thrust_to_wrench` Node
- world 里的 `ApplyLinkWrench` 插件（§4.1 要改 world，一起做）

这一步直接消掉约 256 行自写的竞态处理代码，以及第四周 §9.7 记录的
「clear 会抹掉所有外力源」的隐患。

## 4. 第 2 步：状态反馈

### 4.1 world 需要补插件

本周要动 `auv_underwater.sdf` 两处：删 `ApplyLinkWrench`（§3.2），
并补上传感器系统 —— 这是 §2.2 查出来缺的：

```xml
<plugin filename="libignition-gazebo6-sensors-system.so"
        name="ignition::gazebo::systems::Sensors">
  <render_engine>ogre2</render_engine>
</plugin>
<plugin filename="libignition-gazebo6-imu-system.so"
        name="ignition::gazebo::systems::Imu"/>
```

没有这两个，xacro 里写了 IMU 也不会有任何数据。

### 4.2 反馈源选哪个

`ros_gz_bridge` 实际支持的类型对（`strings` 查 `libros_gz_bridge.so` 确认）：

| ROS 类型 | Gazebo 类型 | 可用 |
|---|---|---|
| `nav_msgs/msg/Odometry` | `ignition.msgs.Odometry` | 是 |
| `sensor_msgs/msg/Imu` | `ignition.msgs.IMU` | 是 |
| `sensor_msgs/msg/FluidPressure` | `ignition.msgs.FluidPressure` | 是 |
| — | `ignition.msgs.Altimeter` | **没找到 ROS 侧配对** |

注意最后一行：Gazebo 侧有 `Altimeter` 消息，但我在 bridge 库里没找到对应的 ROS 类型。
**所以不要把深度反馈押在 altimeter 上**，想用真实深度计应该走
`FluidPressure`（压力换算深度），那是有配对的。

**本周用 `OdometryPublisher`。** 它一个话题同时给位姿和速度，正好覆盖 PID 需要的
全部状态，参数已确认：`odom_frame`、`robot_base_frame`、`odom_publish_frequency`、
`odom_topic`、`tf_topic`、`dimensions`（本项目必须填 `3D`）。挂在顶层 `<gazebo>`：

```xml
<gazebo>
  <plugin filename="ignition-gazebo-odometry-publisher-system"
          name="ignition::gazebo::systems::OdometryPublisher">
    <odom_frame>odom</odom_frame>
    <robot_base_frame>base_link</robot_base_frame>
    <odom_publish_frequency>50</odom_publish_frequency>
    <dimensions>3D</dimensions>
  </plugin>
</gazebo>
```

bridge 加一条 `GZ_TO_ROS`：

```yaml
- ros_topic_name: "/odom"
  gz_topic_name: "/model/auv/odometry"
  ros_type_name: "nav_msgs/msg/Odometry"
  gz_type_name: "ignition.msgs.Odometry"
  direction: GZ_TO_ROS
```

**这是真值反馈，是仿真里的「作弊」**（第四周 §9.5 已经点明）。本周先用它，
因为先要验证的是控制律本身对不对；状态估计是下一个独立任务。
IMU + FluidPressure 的「真传感器」路线建议在 PID 验收签完之后再做，
那时候可以拿真值作为参考基准去评估估计器误差，顺序更合理。

**开工时必须先确认一件事：`/odom` 的 `twist` 是机体系还是世界系。**
这直接决定 PID 要不要做坐标变换，猜错了符号就是反的：

```bash
ros2 topic echo /odom --once
# 让 ROV 偏航 90° 后再发同样的 surge 指令，看 twist.linear.x/y 怎么变：
#   x 仍为正、y 仍为零  -> 机体系，直接用
#   x 变零、y 变正      -> 世界系，深度环可直接用 z，姿态环需先转到机体系
```

## 5. 第 3 步：`/cmd_wrench` 接口定型

按第四周 §6 的方案 1 做，这次没有理由再推后（§2.3）。

`thruster_allocator` 改为订阅 `/cmd_wrench`（`geometry_msgs/msg/Wrench`），
**删掉六个 `gain_*` 参数**，输入直接就是期望的六维力/力矩，单位 N 和 N·m：

```cpp
// 替换 on_cmd_vel
void on_cmd_wrench(const geometry_msgs::msg::Wrench::SharedPtr msg)
{
  Eigen::Matrix<double, 6, 1> desired_wrench;
  desired_wrench << msg->force.x, msg->force.y, msg->force.z,
    msg->torque.x, msg->torque.y, msg->torque.z;
  // 分配矩阵和限幅逻辑保留，但限幅要按 §8.2 改
  ...
}
```

分配矩阵、`completeOrthogonalDecomposition()` 求解都不动。

再留一个薄转换节点 `cmd_vel_to_wrench`，把增益放在这一层，
这样第四周那些 `ros2 topic pub /cmd_vel ...` 的验收命令还能用，
也给以后接 Nav2 留了位置（Nav2 发的是真速度，到时候这个节点换成速度 PID 即可）：

```text
/cmd_vel --[cmd_vel_to_wrench，增益 50/50/40/20/20/20]--> /cmd_wrench --> allocator
         \--[depth_attitude_controller（本周新建）]-------/
```

两个力源都发 `/cmd_wrench`，所以需要定一条规则避免互相覆盖，见 §6.2。

## 6. 第 4 步：控制器设计

### 6.1 分层结构

```text
目标 (z_d, roll_d, pitch_d, yaw_d)
        |
        v
  depth_attitude_controller          <- 本周新建
   - 深度环   PID(z)      -> F_z
   - 横滚环   PD(roll)    -> tau_x
   - 俯仰环   PD(pitch)   -> tau_y
   - 偏航环   PD(yaw)     -> tau_z
   - 浮力前馈 -2.3544 N
        |  /cmd_wrench (6 维)
        v
  thruster_allocator                 <- 改接口 + 改限幅
        |  /thruster_1..8/thrust
        v
  ros_gz_bridge -> Thruster 插件 x8  <- 引擎内每步施力
        |
        v
  Gazebo: 浮力 + 水阻 + 刚体响应
        |  /odom
        \----------> 回到控制器
```

surge / sway 本周**不做闭环**，继续由 `/cmd_vel` 开环走转换节点。
理由：定深定姿是「抗扰动、守住一个设定值」，验收标准清晰；
而水平位置闭环需要先定义轨迹和导航语义，属于 Nav2 那一层的事。

### 6.2 两个力源的仲裁规则

控制器和 `cmd_vel_to_wrench` 都往 `/cmd_wrench` 发，如果各发各的，
后到的消息会覆盖前一条，表现为「深度环时好时坏」，而且极难排查。

定一条简单规则：**控制器负责 z / roll / pitch / yaw 四路，
`cmd_vel_to_wrench` 只负责 x / y 两路**，两者在同一条消息里合并。

实现上最省事的做法是让控制器**同时订阅 `/cmd_vel`**，
把它的 `linear.x`、`linear.y` 乘增益后填进自己输出的 wrench 的 force.x / force.y，
然后只由控制器一个节点发 `/cmd_wrench`。这样：

- 只有一个发布者，不存在覆盖；
- `cmd_vel_to_wrench` 这个独立节点其实就不需要了，少一个进程；
- 关掉控制器时没人发 `/cmd_wrench`，推力归零，安全行为是对的。

代价是控制器节点承担了一点转换职责。可以接受，比两个发布者抢一个话题干净得多。

### 6.3 控制器实现要点

四个环都用同一个 PID 结构，但要处理三件事，否则在这个系统上一定会出问题：

**① 浮力前馈。** 净正浮力 `+2.3544 N` 是一个**恒定已知扰动**。
纯 PID 要靠积分项慢慢把它积出来，期间一直有稳态误差。直接前馈掉：

```cpp
const double f_z = -net_buoyancy_ + pid_z.compute(z_d - z, dz);
// net_buoyancy_ 作为参数，默认 2.3544，符号：浮力向上为正，所以前馈取负
```

前馈之后积分项只需要处理模型误差和水流扰动，`Ki` 可以取得很小。

**② 积分抗饱和。** yaw 轴饱和上限只有 5.544 N·m（§8.1），很容易打满。
必须做 clamping 式抗饱和 —— 输出饱和且误差同号时停止积分：

```cpp
const double raw = kp_*e + ki_*integral_ + kd_*de;
const double sat = std::clamp(raw, out_min_, out_max_);
if (std::abs(raw - sat) < 1e-9 || (raw - sat) * e < 0.0) {
  integral_ += e * dt;       // 只在未饱和、或饱和但误差要把输出拉回时积分
}
```

**③ 微分项用测量速度，不要对误差做差分。** `/odom` 直接给了
`twist.linear.z` 和 `twist.angular.*`，用它们比对误差数值差分好：
没有差分噪声放大，设定值跳变时也不会产生微分冲击（derivative kick）。

```cpp
// 用这个
const double de = 0.0 - measured_velocity;   // 设定速度为 0（定点保持）
// 不要用这个
const double de = (e - e_prev) / dt;
```

设定值变化时若需要跟踪速度，再把期望速度填进去。本周都是定点保持，期望速度为 0。

**④ 角度误差必须归一化到 [-pi, pi]。** yaw 从 179° 到 -179° 实际只差 2°，
不归一化会让控制器朝反方向转一整圈：

```cpp
double wrap_pi(double a) { return std::remainder(a, 2.0 * M_PI); }
```

`std::remainder` 正好给 `[-pi, pi]`，不用自己写循环。

## 7. PID 参数初值推导

所有参数都从模型参数算出来，不是试出来的。这样整定时知道该往哪个方向调，
报告里也能讲清依据。用到的物理量（全部来自 `auv.xacro` 和第四周实测）：

| 量 | 值 | 来源 |
|---|---|---|
| 整机质量 `m` | 12.00 kg | xacro，10.47 + 0.01 + 8×0.19 |
| 惯量 `Ixx/Iyy/Izz` | 0.099 / 0.260 / 0.319 kg·m² | SolidWorks 整机值 |
| 附加质量 `zDotW` | 1.2 kg | xacro（受数值稳定性约束取小值） |
| 附加惯量 `kDotP/mDotQ/nDotR` | 0.01 / 0.05 / 0.05 | xacro |
| 二次阻尼 `zWabsW` | 30.4 N·s²/m² | xacro |
| 二次阻尼 `kPabsP/mQabsQ/nRabsR` | 0.5 / 5.0 / 5.0 | xacro |
| 净正浮力 | +2.3544 N | 第四周实测 |
| 浮心-质心力臂 | 0.0194 m | 第四周 `ign model` 读数 |

### 7.1 深度环

有效质量 `m_eff = m + |zDotW| = 12.0 + 1.2 = 13.2 kg`。

关键一点：**悬停附近阻尼项消失。** 阻尼是纯二次的（`zW = 0`，只有 `zWabsW`），
所以 `v -> 0` 时 `F_drag = -30.4·v·|v| -> 0`。定深到位后速度接近零，
系统退化成**无阻尼的双积分器**：

```text
13.2 · z̈ = F_z + 2.3544        (悬停附近，阻尼可忽略)
```

这直接决定了两件事：

1. **纯 P 控制必然等幅振荡**，微分项不是可选项，是必须的；
2. 第四周观测到的「水面振荡能衰减」靠的是水面附近浮力随深度变化提供的恢复力，
   全浸没定深时没有这个机制，不能指望它。

前馈掉净浮力后按二阶标准型配参数：

```text
Kp = m_eff · ωn²
Kd = 2 · ζ · ωn · m_eff
```

取 `ζ = 0.9`（接近临界阻尼，定深要求不超调优先于快）：

| `ωn` | `Kp` (N/m) | `Kd` (N·s/m) | 1 m 误差需要的力 | 评价 |
|---|---|---|---|---|
| 0.8 | 8.448 | 19.008 | 8.45 N | 偏慢，抗扰能力弱 |
| **1.0** | **13.200** | **23.760** | **13.20 N** | **推荐初值** |
| 1.2 | 19.008 | 28.512 | 19.01 N | 偏激进，易激励俯仰耦合 |

`Ki` 取 **0.5**（很小）。浮力已经前馈，积分只用来吃掉模型误差；
取大了会在饱和时积累，反而制造超调。

### 7.2 深度环的控制权限与水面非线性

权限够用，不是瓶颈。垂向单位力成本 0.3095 N 推力 / N，四个垂推按 ±16.7 N 算，
饱和上限 **53.954 N**：

```text
悬停需要          2.3544 N     占 4.4%
1 m 误差需要     13.2    N     占 24.5%
饱和对应误差      4.09   m     (53.954 / 13.2)
```

所以 4 m 以内的深度变化不会打饱和。**但建议仍加设定值斜坡**（限幅 0.3 m/s）：
不是为了防饱和，而是因为大误差时 13.2 N 的垂向力会通过 §8.1 的耦合激励俯仰，
缓一点更稳。

**水面附近是非线性区，不要在那里整定。** 浮力随浸没体积变化，
等效于给系统加了一个弹簧项，`Kp` 被隐式放大，调出来的参数拿到全浸没就不对了。
第四周正是靠这个弹簧稳在水面的（§4 实测 z 稳定在 `[0.9826, 0.9953]`）。

这里有个**没对上的账**，开工前先测掉：按几何算，`base_link` 在 `z = 0.99` 时
浮力圆柱顶面在 `0.99 + 0.119 = 1.109`，低于水面 `1.2`，应该是**完全浸没**状态，
那就该有满浮力 120.07 N 并继续上浮到约 98% 浸没（`z ≈ 1.08`）才平衡。
但实测平衡位在 `0.99`，差了约 0.09 m。可能是 `graded_buoyancy` 的
`above_depth` 语义与我理解的「水面高度」不一致，也可能是部分浸没的体积积分方式不同。

**这个账不影响定深方案，但影响「水面」这个参考点的可信度。** 处理办法：

```text
第 1 步  测浮力-深度曲线：spawn 在不同 z，记录零推力稳态位置
第 2 步  找出浮力恒定（= 完全浸没）的 z 区间
第 3 步  定深设定值全部取在该区间内，并在报告里写明这个区间
```

建议定深目标取 **`z = -2.0 m` 附近**，足够深，确定在恒定浮力区。

### 7.3 偏航环

有效惯量 `I_eff = Izz + |nDotR| = 0.319 + 0.05 = 0.369 kg·m²`。

和深度环一样是双积分器，而且**更干净** —— 没有恢复力矩，也没有常值扰动
（力矩方向上没有「净浮力」这种东西），所以不需要前馈，`Ki` 可以更小甚至为 0。

取 `ζ = 0.8`：

| `ωn` | `Kp` (N·m/rad) | `Kd` (N·m·s/rad) | 1 rad 误差需要 | 占饱和上限 |
|---|---|---|---|---|
| 1.0 | 0.3690 | 0.5904 | 0.369 N·m | 6.7% |
| **1.5** | **0.8302** | **0.8856** | **0.830 N·m** | **15.0%** |
| 2.0 | 1.4760 | 1.1808 | 1.476 N·m | 26.6% |

推荐 `ωn = 1.5`。虽然 yaw 是最弱轴（上限 5.544 N·m），但 1 rad 误差只用 15%，
余量充足，没必要保守到 1.0。`Ki` 取 **0.05**。

### 7.4 横滚 / 俯仰环：这两个轴性质完全不同

**这两个轴已经有被动恢复力矩，不要按双积分器配参数。**
浮心高于质心 0.0194 m，恢复刚度：

```text
K = B · 力臂 = 120.0744 × 0.0194 = 2.3294 N·m/rad
```

所以开环已经是一个二阶**振荡**系统，不是双积分器：

| 轴 | `I_eff` | 被动 `ωn` | 频率 | 被动阻尼 |
|---|---|---|---|---|
| roll | 0.109 | 4.623 rad/s | 0.736 Hz | `kPabsP = 0.5`，二次，低速趋零 |
| pitch | 0.310 | 2.741 rad/s | 0.436 Hz | `mQabsQ = 5.0`，二次，低速趋零 |

阻尼是纯二次的，小角度时趋零，所以这是一个**几乎无阻尼的振荡器**。
第四周实测「0.5 rad 横滚扰动 1 s 内纠正」说明恢复力矩够强，
但那是大角度（二次阻尼有效）的表现；小角度下会残留长时间轻微摇摆
（第四周 §6.2 记录的后段峰峰值 0.0037 m 就是这个）。

因此**控制目标是加阻尼，不是加恢复力**。参数设计方式反过来：

```text
Kd = 2 · ζ_target · ωn_passive · I_eff      <- 主力项
Kp = 小值，只用来修正恢复力矩的零点偏差
```

| 轴 | `Kd` (ζ=0.7) | `Kd` (ζ=1.0) | 推荐 `Kp` | 推荐 `Kd` | 权限 |
|---|---|---|---|---|---|
| roll | 0.7055 | 1.0078 | 0.5 | **0.71** | 8.016 N·m |
| pitch | 1.1897 | 1.6996 | 1.0 | **1.19** | 7.014 N·m |

取 `ζ = 0.7`。`Ki` 两轴都取 **0**：恢复力矩本身就消除了稳态误差，
加积分只会和被动恢复力打架。

> 如果整定时发现 roll/pitch 根本不需要主动控制（很可能，第四周已经证明能自稳），
> 那就把 `Kp` 也设 0，只留 `Kd` 当阻尼器。这是一个合理的结论，
> 报告里可以写成「被动稳定性设计有效，主动控制只需补阻尼」，比硬凑一个 PID 更诚实。

### 7.5 参数初值汇总

写成 `config/controller.yaml`，整定时只改这个文件：

```yaml
depth_attitude_controller:
  ros__parameters:
    control_rate: 50.0
    net_buoyancy: 2.3544        # N，前馈，向上为正

    depth:   {kp: 13.20, ki: 0.5,  kd: 23.76, out_min: -50.0, out_max: 50.0}
    roll:    {kp:  0.50, ki: 0.0,  kd:  0.71, out_min:  -7.0, out_max:  7.0}
    pitch:   {kp:  1.00, ki: 0.0,  kd:  1.19, out_min:  -6.0, out_max:  6.0}
    yaw:     {kp:  0.83, ki: 0.05, kd:  0.89, out_min:  -5.0, out_max:  5.0}

    max_descent_rate: 0.3       # m/s，设定值斜坡
    odom_timeout: 0.5           # s，超时后输出归零
```

`out_min/out_max` 按 §8.1 的饱和上限留了约 10% 余量，让限幅在分配器之前就生效，
这样 PID 的抗饱和逻辑看到的边界和实际能力一致。

## 8. 推力分配与饱和

### 8.1 分配矩阵的条件数揭示了权限的不均衡

对 `thruster_allocator.cpp:55-75` 的矩阵做 SVD：

```text
奇异值    [2.0006, 1.4146, 1.4143, 0.2400, 0.2099, 0.0990]
条件数    20.21
```

最小奇异值 0.099 对应 yaw。把伪逆逐轴代入单位指令，得到**每个自由度的推力成本
和饱和上限**（水平按 `[-28.0, 30.7]`、垂向按 `±16.7` 计算）：

| 自由度 | 单位成本 | 饱和上限 | 说明 |
|---|---|---|---|
| surge | 0.3536 N/N | 79.196 N | 权限充裕 |
| sway | 0.4546 N/N | 61.597 N | 权限充裕 |
| heave | 0.3095 N/N | 53.954 N | 权限充裕 |
| roll | 2.0833 N/(N·m) | 8.016 N·m | 够用 |
| pitch | 2.3810 N/(N·m) | 7.014 N·m | 够用 |
| **yaw** | **5.0508 N/(N·m)** | **5.544 N·m** | **最弱轴** |

yaw 弱的原因是几何的，不是参数的：四个 45° 水平推进器的偏航力臂只有
0.0354 m（前两个）和 0.0636 m（后两个），因为推力轴接近指向中心。
整机长 0.42 m、宽 0.26 m，力臂却只有 3.5~6.4 cm。

**这是设计事实，本周不改几何。** 处理办法是在参数上承认它：
yaw 的 `out_max` 设 5.0（§7.5），并在整定时优先保证 yaw 不饱和。

### 8.2 限幅有一个 bug，必须和 PID 一起修

`thruster_allocator.cpp:90`：

```cpp
message.data = std::clamp(thrusts[i], min_thrust_, max_thrust_);
```

`min_thrust_ = -28.0`、`max_thrust_ = 30.7` 被**无差别套给 8 路**。
但这是水平推进器的额定值，垂向推进器只有约 **16.7 N**（第四周 PPT 第 4 页）。
于是深度环完全可能要到 20 N 的垂向推力，分配器放行，
而实际推进器给不出来 —— 仿真里表现为「PID 参数算得对但响应就是不够」，
极难定位。

改法：限幅改为逐路配置，从 `thrusters.yaml` 读（顺带推进第四周 §7 的几何收敛）：

```yaml
thrusters:
  - name: thruster_1
    xyz: [0.18, 0.13, 0.01]
    axis: [0.7071067811865476, 0.7071067811865476, 0.0]
    role: horizontal
    max_thrust: 30.7
    min_thrust: -28.0
  - name: thruster_3
    role: vertical
    max_thrust: 16.7
    min_thrust: -16.7      # 反向额定值待确认，见 §13
```

### 8.3 饱和时怎么处理：逐路裁切会改变合力方向

伪逆给出的是最小二范数解，8 路推力是一个整体。单独把某一路裁掉，
实际合成的 wrench 就不再是期望值了 —— 方向也会偏。举例：期望纯 heave 时
`thruster_3/4` 要 0.3095、`thruster_5/6` 要 0.1905（已验证此解的俯仰分量为 0）；
如果只裁 `thruster_3/4`，前后不对称，立刻产生寄生俯仰力矩。

> 顺带一个值得记录的点：如果按「四个垂推平均分」来凑 heave（看起来很自然），
> 实测会漏出 **0.025 N·m** 的俯仰力矩，因为垂推 x 坐标不对称
> （0.08, 0.08, -0.13, -0.13，和不为零）。现在的伪逆解自动处理了这个不对称，
> 这是用分配矩阵而不是手工凑的直接好处。

**基线做法：等比缩放，保方向不保幅值。**

```cpp
Eigen::Matrix<double, 8, 1> thrusts =
  allocation_.completeOrthogonalDecomposition().solve(desired_wrench);

double scale = 1.0;
for (Eigen::Index i = 0; i < 8; ++i) {
  const double lim = thrusts[i] > 0.0 ? max_thrust_[i] : min_thrust_[i];
  if (std::abs(thrusts[i]) > 1e-9) {
    scale = std::min(scale, std::abs(lim / thrusts[i]));
  }
}
thrusts *= scale;           // 合力方向不变，幅值按比例降
saturated_ = (scale < 1.0); // 发诊断话题，PID 抗饱和要用
```

代价是饱和时所有轴一起降，包括正在对抗浮力的深度环。
如果整定中发现这会导致掉深，再升级成**分优先级**：
先满足 z/roll/pitch/yaw，用剩余余量放 surge/sway。
建议**先用等比缩放**，只有在实测观察到掉深时才加优先级逻辑 —— 不要预先优化。

把 `saturated_` 和缩放系数发一个 `/thrust_saturation` 诊断话题
（`std_msgs/msg/Float64`，值为 scale）。整定时这个话题比看推力曲线直观得多。

## 9. 代码结构改动

```text
src/auv_control/
  src/
    thruster_allocator.cpp        改：订阅 /cmd_wrench，逐路限幅，等比缩放，诊断话题
    thrust_to_wrench.cpp          删（256 行，整个文件）
    depth_attitude_controller.cpp 新建，约 250 行
    pid.hpp                       新建，约 60 行，带抗饱和的 PID 类
  config/
    controller.yaml               新建，§7.5
  CMakeLists.txt                  改：删 thrust_to_wrench 及 ignition 依赖，加新节点

src/auv_description/
  urdf/auv.xacro                  改：8 套 revolute 螺旋桨关节 + 8 个 Thruster 插件
                                      + OdometryPublisher 插件；0.707 改精确值
  worlds/auv_underwater.sdf       改：删 ApplyLinkWrench，加 Sensors + Imu
  config/gz_thruster_bridge.yaml  改：话题名换成插件命名空间形式，加 /odom
  config/thrusters.yaml           改：补逐路 max_thrust/min_thrust
  launch/gazebo_auv_fortress.launch.py
                                  改：删 thrust_to_wrench，加控制器节点
```

净效果是**代码量基本不变**（删 256 行、加约 310 行），但自写的引擎交互逻辑
全部换成了官方插件，维护面小了很多。

## 10. 实施步骤

每步都带一个**验证门**。门没过就不要往下做 —— 第四周的经验是，
把两个未验证的改动叠在一起，出问题根本定位不了
（当时「浮力几何」和「附加质量崩溃」就是靠 8 组交叉实验才分开的）。

### 第 0 步：量掉 §2.1 的占空比（0.5 天）

**先测，不要先改。** 这是整个方案的前提，如果测出来不是 50%，
后面的方案 A 就没必要做，直接省两天。

```bash
# 启动现有系统（不改任何代码）
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater headless:=true

# 另一终端：发一个连续变化的指令，模拟 PID 输出
ros2 topic pub -r 50 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.1}}' &
# 用正弦指令更接近 PID 行为：
python3 -c "
import rclpy, math
from rclpy.node import Node
from geometry_msgs.msg import Twist
rclpy.init(); n = rclpy.create_node('sweep')
p = n.create_publisher(Twist, '/cmd_vel', 10); t = 0.0
def cb():
    global t
    m = Twist(); m.linear.x = 0.1 + 0.02 * math.sin(2 * math.pi * 0.2 * t)
    p.publish(m); t += 0.02
n.create_timer(0.02, cb); rclpy.spin(n)"

# 第三终端：数 wrench 和 clear 的条数
timeout 30 ign topic -e -t /world/auv_underwater/wrench/persistent | grep -c '^entity'
timeout 30 ign topic -e -t /world/auv_underwater/wrench/clear | grep -c '^name'
```

**判据：**

| 观测 | 结论 | 行动 |
|---|---|---|
| wrench ≈ clear ≈ 700~750 条/30 s | 每周期都在重发，占空比约 50% | 按方案 A 改，继续第 1 步 |
| wrench 个位数 | 门限有效，占空比 100% | §2.1 推导有误，跳过第 1 步，直接做第 2 步 |

同时记录稳态速度。如果正弦指令下的平均速度明显低于同等平均推力的恒定指令
（第四周基线 0.564 m/s），那就是占空比损失的直接证据。

### 第 1 步：施力链路改 set 语义（2 天）

按 §3.2 改。**分两个子步，各自独立验证：**

子步 1a —— 只加 revolute 关节和螺旋桨 link，**先不挂 Thruster 插件**：

```bash
xacro src/auv_description/urdf/auv.xacro > /tmp/auv.urdf   # 展开无报错
ign sdf -p /tmp/auv.urdf | grep -c 'type="revolute"'       # 应为 8
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater headless:=true
ign model -m auv | grep -E 'Name:|Mass'                    # 整机仍为 12.00 kg
```

**门：整机质量仍是 12.00 kg，零推力下仍稳在水面平衡位，server 不崩。**
这一步单独验是因为第四周已经有过「加 link 污染惯量」和
「插件导致 ODE abort」两次先例，要把「几何改动」和「插件引入」分开。

子步 1b —— 挂 8 个 Thruster 插件，改 bridge，删 `thrust_to_wrench` 和
`ApplyLinkWrench`，然后**标定 `thrust_coefficient`**：

```bash
# 确认插件初始化成功（失败会打印 "Plugin won't be initialized"）
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater headless:=true 2>&1 | grep -iE 'thruster|initial'
ign topic -l | grep cmd_thrust        # 应有 8 条

# 单推进器标定：只给 thruster_1 发 10 N，其余为 0
ros2 topic pub -r 50 /thruster_1/thrust std_msgs/msg/Float64 '{data: 10.0}'
```

`thruster_1` 是 45° 水平推进器，10 N 推力在机体 x 方向的分量是
`10 × cos45° = 7.071 N`，同时会产生 yaw 力矩，所以不要用整机速度直接反推。
**更干净的标定方式：四个水平推进器同时发同一个值**，yaw 力矩对消，
只剩纵向合力 `4 × T × cos45° = 2.828·T`：

```text
发 T = 1.7678 N（第四周工况）  -> 合力 5.0 N  -> 理论终速 sqrt(5.0/15.3) = 0.5717 m/s
```

**门：稳态速度落在 0.55~0.58 m/s，与第四周 0.564 m/s 一致。**
偏低就说明 `thrust_coefficient` 偏小，按 `实测²/理论²` 的比例调整后重测。
这一步把新链路和已验证的旧基线对齐，是整个迁移的核心验证。

同时重跑第四周 §5 的 surge 验收，并确认一件新事：

```bash
# 现在不该再有任何 wrench 话题流量
ign topic -l | grep -c wrench        # ApplyLinkWrench 已删，应为 0
```

### 第 2 步：状态反馈接入（0.5 天）

按 §4 改 world 和 xacro，加 bridge 条目。

```bash
ros2 topic hz /odom                  # 应为 50 Hz
ros2 topic echo /odom --once
```

**门：`/odom` 以 50 Hz 出数据；零推力悬停时 `twist` 各项接近 0；
并且按 §4.2 最后那段确认了 `twist` 的坐标系。**

坐标系这件事必须在写控制器之前定掉，否则姿态环的符号会错，
而符号错的表现是「发散」，看起来像参数问题，实际不是。

### 第 3 步：接口改造（0.5 天）

按 §5 改 `thruster_allocator`，按 §8.2、§8.3 改限幅和饱和处理。

```bash
# 用等效 wrench 复现第四周基线：linear.x=0.1 对应 force.x=5.0
ros2 topic pub -r 10 /cmd_wrench geometry_msgs/msg/Wrench '{force: {x: 5.0}}'
ros2 topic echo /thruster_1/thrust --once     # 应为 1.7678
ros2 topic echo /thrust_saturation --once     # 应为 1.0（未饱和）
```

**门：`force.x = 5.0` 下 `thruster_1` 输出 1.7678 N、稳态速度仍是 0.564 m/s。**
这是纯接口改造，数值必须和第 1 步完全一致 —— 任何偏差都说明改坏了。

顺便测一下饱和逻辑：

```bash
ros2 topic pub -r 10 /cmd_wrench geometry_msgs/msg/Wrench '{torque: {z: 20.0}}'
# 20 N·m 远超 yaw 上限 5.544，应看到 scale < 1，且 8 路都没超各自额定值
ros2 topic echo /thrust_saturation --once     # 应约为 0.277 (5.544/20)
```

### 第 4 步：控制器实现（1.5 天）

按 §6、§7 写 `pid.hpp` 和 `depth_attitude_controller.cpp`。

**先只开深度环**，roll/pitch/yaw 的增益全设 0。一次只接一个环，
这样任何异常都能归因到唯一的新增项：

```bash
ros2 run auv_control depth_attitude_controller \
  --ros-args --params-file src/auv_control/config/controller.yaml \
  -p roll.kp:=0.0 -p roll.kd:=0.0 \
  -p pitch.kp:=0.0 -p pitch.kd:=0.0 \
  -p yaw.kp:=0.0 -p yaw.kd:=0.0
```

**门（分三小步，顺序不能换）：**

| 小步 | 测试 | 通过条件 |
|---|---|---|
| 4a | 只开前馈，PID 增益全 0 | ROV 在当前深度**近似悬停**，竖直漂移速度 < 0.02 m/s |
| 4b | 开 Kp、Kd，设定值 = 当前深度 | 保持不动，不振荡 |
| 4c | 设定值阶跃 1 m | 收敛到稳态误差 < 0.05 m，超调 < 20% |

4a 这一步单独验很重要：它只检验 `net_buoyancy = 2.3544` 这一个数对不对。
如果前馈之后还在持续上浮或下沉，说明净浮力实测值和 xacro 算的不一致
（也可能和 §7.2 那笔没对上的账有关），**先把这个数修对再开 PID**，
否则积分项会去补一个本该前馈掉的常值误差，参数就整定歪了。

深度环过了再依次加 yaw、roll、pitch，每加一个重跑一次 4b/4c 对应的测试。

### 第 5 步：整定与验收（1.5 天）

**不要凭感觉调。** 按 §7 的公式，整定的自由度其实只有 `ωn` 和 `ζ` 两个，
`Kp`/`Kd` 由它们算出来。这样调参有方向，也能写进报告讲清依据：

```text
响应太慢             -> 加 ωn（Kp、Kd 同时按公式变）
超调过大             -> 加 ζ
稳态误差不收敛        -> 先查前馈对不对，再小幅加 Ki
高频抖动 / 推力抖     -> 降 Kd；若 Kd 不能降，检查 /odom 速度是否有噪声
饱和频繁（scale < 1） -> 降 ωn，或降设定值斜坡
```

每轮只改一个量，记录下来。建议整定记录直接写成表格存档：

| 轮次 | 轴 | ωn | ζ | Kp | Kd | 上升时间 | 超调 | 稳态误差 | 结论 |
|---|---|---|---|---|---|---|---|---|---|
| 1 | depth | 1.0 | 0.9 | 13.20 | 23.76 | | | | 初值 |

这张表是整定工作的交付物之一 —— 它证明参数是推出来并验证过的，不是试出来的。

## 11. 验收标准

全部在**单实例、水下 world、全浸没深度**（`z` 取 §7.2 测出的恒定浮力区）下验。
前三条是回归项，证明没有把第三、四周已经验收过的东西改坏。

| # | 项目 | 通过条件 | 性质 |
|---|---|---|---|
| 1 | 整机质量与惯量 | 仍为 12.00 kg，`ign model -m auv` 读数不变 | 回归 |
| 2 | 零推力浮力稳定 | 仍稳在水面平衡位，竖直加速度拟合 ≈ 0 | 回归 |
| 3 | surge 终速 | `force.x = 5.0 N` 下稳态 0.55~0.58 m/s | 回归 |
| 4 | 施力链路占空比 | 不再有 wrench/clear 话题；推力连续变化时力不断续 | 新增 |
| 5 | `/odom` 反馈 | 50 Hz，坐标系已确认并写入文档 | 新增 |
| 6 | 定深保持 | 稳态误差 < 0.05 m，无持续振荡 | 新增 |
| 7 | 定深阶跃 | 1 m 阶跃超调 < 20%，5 s 内进入 ±0.05 m | 新增 |
| 8 | 定深抗扰 | 加 10 N 垂向扰动 3 s，撤除后回到 ±0.05 m | 新增 |
| 9 | 定偏航保持 | 稳态误差 < 2°，无持续振荡 | 新增 |
| 10 | 定偏航阶跃 | 90° 阶跃超调 < 20%，5 s 内进入 ±2° | 新增 |
| 11 | 横滚/俯仰阻尼 | 0.3 rad 扰动后衰减比第四周被动基线更快，且不振荡 | 新增 |
| 12 | 耦合检查 | 定深期间 roll/pitch/yaw 偏差 < 5°；定偏航期间深度偏差 < 0.1 m | 新增 |
| 13 | 推力限幅 | 8 路均不超各自额定值；垂向不超 ±16.7 N | 新增 |
| 14 | 饱和行为 | 超权限指令下 `scale < 1`、合力方向不变、不发散 | 新增 |
| 15 | 失效安全 | `/odom` 断开 0.5 s 后推力归零 | 新增 |

第 6、9 条是本周的核心 —— 它们是「有闭环控制」的最小证明。
第 12 条容易被忽略但很重要：定深用的是四个垂推，它们的 x 坐标不对称（§8.3），
如果分配矩阵或限幅改错了，最典型的表现就是定深时俯仰慢慢跑掉。

第 15 条是安全项，不要省。真机上 `/odom` 断了还在发推力是危险行为，
仿真里就把这个习惯立起来。

## 12. 验收命令

### 12.1 环境准备

```bash
cd ~/auv_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select auv_description auv_control
source install/setup.bash

# 开测前确认没有残留进程（第四周 §8 的规矩，继续保持）
ps -ef | grep -E 'ign gazebo|gz sim|thruster_allocator|depth_attitude|parameter_bridge' \
  | grep -v grep
```

该命令无输出才能启动下一次仿真。本周新增了控制器节点，残留进程的危害比以前更大 ——
两个控制器同时发 `/cmd_wrench` 会互相覆盖，表现为「参数怎么调都不对」。

### 12.2 启动

```bash
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater spawn_z:=-2.0
```

`spawn_z` 需要在 launch 里新增一个参数（当前 `-z 1.0` 是硬编码的，
见 `gazebo_auv_fortress.launch.py:52`）。定深测试要在全浸没区做（§7.2），
每次手改 launch 文件不现实。

### 12.3 逐项测试命令

**验收项 6 / 7：定深保持与阶跃**

```bash
# 设定值话题（控制器订阅）
ros2 topic pub -1 /setpoint/depth std_msgs/msg/Float64 '{data: -2.0}'
# 记录 30 s
timeout 30 ros2 topic echo /odom --field pose.pose.position.z > /tmp/depth.txt

# 阶跃：-2.0 -> -3.0
ros2 topic pub -1 /setpoint/depth std_msgs/msg/Float64 '{data: -3.0}'
timeout 20 ros2 topic echo /odom --field pose.pose.position.z > /tmp/step.txt

# 算超调与稳态误差
python3 -c "
import numpy as np
z = np.loadtxt('/tmp/step.txt'); z0, zd = z[0], -3.0
over = (z.min() - zd) / (zd - z0) * 100 if zd < z0 else (z.max()-zd)/(zd-z0)*100
print(f'初值 {z0:.3f}  末值 {z[-1]:.3f}  稳态误差 {abs(z[-1]-zd):.4f} m')
print(f'超调 {abs(over):.1f}%   后段峰峰值 {np.ptp(z[-len(z)//4:]):.4f} m')"
```

**验收项 8：抗扰**

扰动用 Gazebo 的瞬时 wrench 注入，不经过控制链路，所以是干净的外部扰动：

```bash
# 注意：world 里 ApplyLinkWrench 已删（§3.2），测抗扰需要临时加回
# 或者用更简单的办法——改设定值造成等效扰动，二者等价性在报告里说明
ign service -s /world/auv_underwater/set_pose --reqtype ignition.msgs.Pose \
  --reptype ignition.msgs.Boolean --timeout 300 \
  --req 'name: "auv", position: {z: -2.3}'
# 强制位移 0.3 m，观察是否回到 -2.0
```

**验收项 9 / 10：定偏航**

```bash
ros2 topic pub -1 /setpoint/yaw std_msgs/msg/Float64 '{data: 1.5708}'   # 90°
timeout 20 ros2 topic echo /odom --field pose.pose.orientation > /tmp/yaw.txt
```

**验收项 12：耦合**

```bash
# 定深阶跃期间同时监控姿态
timeout 20 ros2 topic echo /odom --field pose.pose > /tmp/coupling.txt
# 转成欧拉角检查 roll/pitch/yaw 偏差是否都 < 5°
```

**验收项 13 / 14：限幅与饱和**

```bash
# 8 路同时监控，确认垂向不超 ±16.7
for i in $(seq 1 8); do
  (timeout 15 ros2 topic echo /thruster_$i/thrust --field data > /tmp/t$i.txt &)
done
ros2 topic pub -r 10 /cmd_wrench geometry_msgs/msg/Wrench '{torque: {z: 20.0}}'
sleep 15
python3 -c "
import numpy as np
lim = {3:16.7, 4:16.7, 5:16.7, 6:16.7}
for i in range(1, 9):
    t = np.loadtxt(f'/tmp/t{i}.txt')
    print(f'thruster_{i}: max|T| = {np.abs(t).max():7.3f}  额定 {lim.get(i, 30.7)}')"
```

**验收项 15：失效安全**

```bash
# 杀掉 bridge，切断 /odom
pkill -f parameter_bridge
sleep 1
ros2 topic echo /thruster_1/thrust --once     # 应为 0.0
```

## 13. 需要确认的问题

前两个会卡住动手，建议开工前问掉或测掉。

1. **垂向推进器的反向额定推力**（卡 §8.2 的逐路限幅配置）。
   现有文档只给了正向 `16.7 N`（第四周 PPT 第 4 页），反向值没有记录。
   水下推进器正反推力通常不对称（反转时螺旋桨效率低），水平推进器就是
   `+30.7 / -28.0`，差 9%。垂向如果也按对称的 `±16.7` 填，下潜能力会被高估。
   **拿不到数据时的保守做法：反向按正向的 85% 取，即 `-14.2 N`**，
   并在报告里写明这是估值。

2. **全浸没区的深度范围**（卡 §7.2，所有定深测试的前提）。
   这个不需要问人，自己测：spawn 在 `z = -1, -2, -3, -5`，
   各记录零推力下的稳态位置和净浮力表现，找出浮力恒定的区间。
   顺便把 §7.2 那笔「平衡位 0.99 vs 几何预测 1.08」的账查清楚。

3. **是否现在就做 Thruster 插件迁移**（§3 的方案选择）。
   这是本周最大的决策点：它会推翻第三、四周的推力链路验收，需要重做。
   我的判断是必须做（§2.1 的占空比问题绕不开），但如果老师认为
   「先出一个能演示的定深效果」优先级更高，那就走方案 C 并明确标注参数不可信。
   **建议把 §2.1 的实测数据（第 0 步）拿给老师看之后再定**，有数据好讨论。

4. **定深/定姿的精度指标**。§11 里的 `0.05 m` 和 `2°` 是我按工程常规定的，
   不是题目要求。如果毕设有明确指标（比如定深 ±0.1 m），按那个来，
   验收标准可以放宽，整定工作量也会小不少。

5. **roll / pitch 到底要不要主动控制**。第四周已经证明被动自稳有效
   （0.5 rad 扰动 1 s 内纠正）。如果答辩不要求这两个轴的主动控制，
   §7.4 可以只留 `Kd` 当阻尼器，`Kp` 设 0，省掉两个环的整定。
   这个结论本身是有价值的（说明被动稳定性设计对了），不是偷懒。

## 14. 风险与注意事项

**① 真值反馈会让 PID 参数偏乐观，这是本周最大的隐性风险。**
`/odom` 是无噪声、无延迟的真值（§4.2）。微分项 `Kd` 在干净速度信号上可以取得很大，
但换成真实 IMU + 深度计之后，噪声会被 `Kd` 放大成推力抖动，参数必须回调。
**所以本周整定出来的 `Kd` 要当成上界，不是最终值。**
报告里要写明这一点，别讲成「PID 已整定完成」。

**② 迁移会推翻已有验收，时间要留够。** 第四周 §12 已经预警过这条。
缓解办法是 §10 第 1 步的两个子步都对齐到第四周的量化基线
（12.00 kg、0.564 m/s），数值对不上就不往下走。

**③ 8 个 revolute 关节可能引入新的数值问题。** 第四周有过先例：
附加质量取到接近本体质量时，状态发散为 NaN 并触发 ODE 的 AABB 检查导致
server abort。新增 8 个自由度（虽然螺旋桨质量只有 1e-5 kg）会改变 DART 的求解规模。
**出现崩溃或实时率明显下降时，立即切 §3.1 的方案 B，不要在方案 A 上硬耗。**

**④ 悬停附近没有阻尼。** 二次阻尼在低速时趋零（§7.1），所以定深到位后
系统是无阻尼双积分器。这意味着 `Kd` 不能省，而且任何让 `Kd` 失效的因素
（速度反馈丢失、滤波延迟过大）都会直接导致等幅振荡。

**⑤ yaw 权限只有 5.544 N·m，是几何决定的。** 整定时如果发现偏航响应始终不够快，
不要一味加 `Kp` —— 加到饱和就只是让推力常打满。正确的处理是接受这个带宽上限，
或者作为一条设计反馈记录下来（45° 布置对偏航力臂不利）。

**⑥ `/cmd_wrench` 只能有一个发布者。** §6.2 已经给了规则（控制器统一发），
但测试时很容易手动 `ros2 topic pub` 一条上去调试，然后忘了关。
症状是「控制器像是失效了」。排查第一步始终是 `ros2 topic info /cmd_wrench -v`
看发布者数量。

**⑦ 浮力圆柱 1 mm 径向余量的约束仍然有效。** 本周加的是螺旋桨 link 和关节，
不动浮力几何和本体碰撞半径，所以不受影响。但如果整定中为了改善 yaw 权限
而动推进器位置，必须重新核对 `buoy_z + buoy_radius < collision_radius`。

## 15. 工作量与排期

| 步骤 | 内容 | 工时 | 依赖 |
|---|---|---|---|
| 0 | 量占空比（§10 第 0 步） | 0.5 d | — |
| 1 | 施力链路改 set 语义 | 2.0 d | 第 0 步结论 |
| 2 | 状态反馈接入 | 0.5 d | 第 1 步 |
| 3 | `/cmd_wrench` 接口 + 限幅修复 | 0.5 d | 可与第 2 步并行 |
| 4 | 控制器实现 | 1.5 d | 第 2、3 步 |
| 5 | 整定与验收 | 1.5 d | 第 4 步 |
| | **合计** | **6.5 d** | |

两个可以压缩的地方：

- 第 0 步如果测出占空比是 100%，第 1 步直接跳过，**省 2 天**。
  所以第 0 步一定要先做，它是本周最高性价比的半天。
- 第 3 步与第 2 步无依赖，可并行。

**本周明确不做**（避免范围蔓延）：

- surge / sway 位置闭环 —— 属于导航层，需要先定义轨迹语义
- 真实传感器（IMU / FluidPressure）与状态估计 —— 等控制律验证完再做，
  那时可以用真值作基准评估估计器误差
- Nav2 适配 —— 依赖上面两项
- 水动力系数 CFD / 实测标定 —— 独立任务，不影响控制律结构
- xacro 侧用 `xacro.load_yaml()` 读几何（第四周 §7 的后半段）——
  本周只把逐路推力限幅收到 `thrusters.yaml`，几何去重留到以后

## 16. 交付物

1. 可运行的定深 / 定姿闭环，`§11` 的 15 条验收逐项签核并留实测数据
2. `config/controller.yaml` —— 参数及其推导依据（§7）
3. 整定记录表（§10 第 5 步）—— 证明参数是推出来并验证过的
4. `thrust_coefficient` 标定结果（§10 第 1b 步）
5. 全浸没区深度范围实测结果，以及 §7.2 那笔账的结论
6. 本文档的更新版 —— 把推导值替换成实测值，标注哪些是估值

---

> 附注：`docs/` 下已存在一个空目录 `week 5`（名字里带空格），
> 与 `week1`~`week4` 的命名不一致，且带空格的路径在命令行里每次都要加引号。
> 本文档放在 `docs/week5/`。那个空目录建议删掉，但我没有动它 ——
> 如果是有意创建的，告诉我，我把文档移过去。



