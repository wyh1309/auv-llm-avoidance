# T0b 推进器力矩赤字诊断

## 测量设置

- 日期：2026-11-17
- world：`auv_underwater`
- 启动：`enable_controller:=false headless:=true`
- 每次只改变一个 xacro 参数，测量后恢复；最终 xacro 与基线一致。
- 单推进器输入：`/thruster_1/thrust = 7.0710678119 N`
- 角速度取 `/odom` 四元数相邻帧求导得到的 `w_body_z`；pitch 取同一四元数。

## 预测

`thruster_1` 的分配器几何为：

```text
F = (7.071, 7.071, 0) N
r = (0.18, 0.13, 0.01) m
tau_z = r_x F_y - r_y F_x = 0.35355 N m
```

按 `nRabsR=-5.0`，预测稳态角速度为：

```text
sqrt(0.35355 / 5.0) = 0.26599 rad/s
```

## 测量结果

| 测量 | 改动 | `w_body_z` 稳态 | pitch 均值 | 结论 |
|---|---|---:|---:|---|
| 测 1 | 基线：damping `0.001`，惯量 `1e-9` | 约 `-0.26` 至 `-0.32 rad/s` | 约 `-0.20` 至 `-0.32 rad` | 不低于预测量级，排除明显的施力环节缩水 |
| 测 2 | prop joint damping `0.001 → 0` | `-0.26153 rad/s` | `-0.20325 rad` | 阻尼去除没有恢复到 `0.266 rad/s` 以上的预期量级；未显示为主因 |
| 测 3 | prop inertia `1e-9 → 1e-3`，恢复 damping `0.001` | `+0.12079 rad/s` | `-0.04694 rad` | 未恢复单推进器预测响应，但显著改变动力学响应 |

测 1 记录：`logs/t0b_measure1_odom.csv`、`logs/t0b_measure1_launch.log`。

测 2 记录：`logs/t0b_measure2_odom.csv`、`logs/t0b_measure2_launch.log`。

测 3 记录：`logs/t0b_measure3_odom.csv`、`logs/t0b_measure3_launch.log`。

## 与 T6b 的交叉结果

测 3 的原始 IMU 角速度 RMS 为：

```text
(0.009865, 0.048131, 0.012645) rad/s
```

没有复现基线模型的 `omega_x ≈ 1.6 rad/s` 伪量。因此，增大 prop 惯量同时消除了
T6b 已定位的 IMU 伪量；但在当前单推进器测试中没有恢复理论 yaw 响应，不能把它
直接写成已验证的力矩修复。

## 1e-4 惯量下的瞬态拟合

为避免把不可靠的稳态值当成力矩，采用最终通过 T6b 三轴判据的
`thruster_prop_inertia=1e-4 kg·m²`，单独给 `thruster_1` 施加 `10 N`，记录完整
`w_body_z` 上升段。原始数据：`logs/t0b_transient_1e4_odom.csv`，启动与发布日志：
`logs/t0b_transient_1e4_launch.log`、`logs/t0b_transient_1e4_pub.log`。

拟合使用上升段的动力学形式：

```text
dr/dt = (tau_fit - 5.0 * |r| * r) / I_eff
```

对平滑后的 `r=w_body_z` 求导，以 `1` 和 `|r|r` 线性拟合，保留响应已脱离噪声
且尚未进入长时间稳态的平台段（`r >= 0.005 rad/s`）。采样覆盖仿真时刻
`5.096--14.876 s`，响应从约 `0` 上升到约 `0.14 rad/s`。

本次补算明确采用集总后的有效偏航惯量：

```text
Izz_eff = body_izz + sum(m_housing * r_i^2) + nDotR
        = 0.2545 + 0.185 * 0.3334 + 0.05
        = 0.366179 kg m^2
```

其中 `0.2545` 来自 xacro 的 `body_izz`，`0.3334 m^2` 是 8 个 housing 安装位置
到 base_link z 轴的平方距离和，`nDotR=0.05` 是附加惯量项。对最终确认 CSV 的
拟合窗口为 `8.465--19.325 s`，共 333 点；线性拟合残差 RMS 为
`0.07893 rad/s^2`，最大绝对残差为 `0.28997 rad/s^2`，`R^2=0.2731`。

| 输入 | 理论 `tau_z` (N m) | `tau_fit` (N m) | 拟合/理论 |
|---|---:|---:|---:|
| `thruster_1=10 N` | `0.3536` | `0.0800` | `0.226` |

拟合出的阻尼为 `c_fit=4.1864 N m s^2/rad^2`，与 xacro 的
`|nRabsR|=5.0` 相差约 16.3%。如果错误地只用 `body_izz=0.2545`，同一拟合会得到
`tau_fit=0.0556 N m`、`c_fit=2.9096`；因此必须报告 `Izz_eff`，否则会把惯量
口径误当成力矩赤字。

这只是惯量定值后的瞬态基线，不把它写成 T0b 最终结论；后续 T0b 复测仍需按同一
瞬态方法逐项比较。

## 质量候选阶梯复核

修正质量记账后保持每台推进器总重不变：housing=`0.185 kg`、prop=`0.005 kg`，
两者同一 xyz。依次测试 `I=2e-6、5e-6、2e-5 kg m²`。第一档 IMU 通过但
`tau_fit=0.0946 N m`、比值 `0.268`；第二、三档分别因 `ω_y` 超门槛失败，且
没有有效瞬态上升段。完整日志见 `logs/exp_correct_m005_i2e6_*`、
`logs/exp_correct_m005_i5e6_*`、`logs/exp_correct_m005_i2e5_*`。

质量记账保持 `housing=0.185 kg, prop=0.005 kg`；惯量参数按重复实验结果回到物理
值 `I=2e-6 kg m²`。这不会改变已测出的力矩链条结论；力矩赤字不能继续归因于惯量。

## 限幅检查

将 prop joint 的 velocity limit 从 `1000` 临时抬到 `5000 rad/s`，其余参数保持
`housing=0.190 kg, prop=1e-5 kg, I=1e-4 kg m²`，重新测 `thruster_1=10 N`：

| 项目 | 实测/计算 |
|---|---:|
| `tau_fit` | `0.0971 N m` |
| `tau_fit / 0.3536` | `0.2746` |
| 实际稳态关节角速度 | `388.9 rad/s` |
| 理论角速度 `sqrt(F/(Ct*rho*D^4))` | `392.8 rad/s` |

实际速度与 `Ct=0.005, rho=1000, D=0.06` 的推力反算值相符；抬高限幅没有恢复
力矩，因此排除 velocity limit 是本次力矩赤字主因。限幅已恢复为 `1000`。

## 逐推进器力臂核对

### A：四个水平推进器分别施加 10 N

每次都使用独立仿真，其他推进器不发指令；角速度为四元数求导得到的
`w_body_z`。理论值按任务单给出的 `tau_z` 系数和 `sqrt(tau_z/5)` 计算。

| 推进器 | 理论 `tau_z` (N m) | 理论 `|w_body_z|` (rad/s) | 实测 `w_body_z` (rad/s) | pitch 均值 (rad) |
|---|---:|---:|---:|---:|
| 1 | +0.3536 | 0.2660 | -0.0913 | -0.2718 |
| 2 | -0.3536 | 0.2660 | +0.1003 | -0.2722 |
| 7 | -0.6364 | 0.3568 | +0.0867 | -0.2783 |
| 8 | +0.6364 | 0.3568 | -0.0760 | -0.2903 |

日志：`logs/t0b_individual_{1,2,7,8}_odom.csv` 及对应的 launch/pub 日志。

t7/t8 的实测幅值没有明显高于 t1/t2，未出现理论上应有的 `0.357 rad/s`；四个
符号也均与分配器表中的 `tau_z` 符号相反。该组 10 N 实测的绝对幅值与前一轮
单推进器记录不一致，因此这里只记录数据，不把它单独当作已完成的标定结论。

### B：运行时 SDF joint 结构

由 `/world/auv_underwater/dynamic_pose/info` 和 `ign model -m auv -j ...` 核对：

| 推进器 | 运行时位置 (m) | 运行时 axis |
|---|---|---|
| 1 | `(0.18, 0.13, 0.01)` | `( +0.707107, +0.707107, 0 )` |
| 2 | `(0.18, -0.13, 0.01)` | `( +0.707107, -0.707107, 0 )` |
| 7 | `(-0.22, 0.13, 0.01)` | `( -0.707107, +0.707107, 0 )` |
| 8 | `(-0.22, -0.13, 0.01)` | `( -0.707107, -0.707107, 0 )` |

这些值与 `src/auv_control/src/thruster_allocator.cpp` 的 positions/axes 表逐项
一致；t7/t8 的 `x=-0.22` 和轴符号没有被运行时 SDF 改写。joint dump 日志为
`logs/t0b_joint_thruster_{1,2,7,8}_prop_joint.txt`。

### C：t1+t8 叠加

同时发布 `thruster_1=10 N` 与 `thruster_8=10 N`。理论合力矩为
`0.3536+0.6364=0.9900 N m`，理论 `|w_body_z|=0.4450 rad/s`；实测
`w_body_z=+0.0599 rad/s`（稳态均值），明显偏低。按步骤 C 要求在此停止，
不再追加实验。

日志：`logs/t0b_pair_18_odom.csv`、`logs/t0b_pair_18_launch.log`。

## 结论

<!-- 留空，由人根据测 1--3、限幅数据和 T6b 交叉结果拍板。 -->
