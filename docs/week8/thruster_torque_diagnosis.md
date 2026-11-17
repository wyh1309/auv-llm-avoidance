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

## 限幅检查

prop joint 的 URDF velocity limit 仍为 `1000 rad/s`。此前基线 yaw 测量从 state
读取的 `thruster_1_prop` 角速度向量模长为约 `1001.06 rad/s`，因此运行点贴近或
略过该限幅；这可能影响推力/力矩测试，但本卡没有顺手修改限幅。

## 结论

<!-- 留空，由人根据测 1--3、限幅数据和 T6b 交叉结果拍板。 -->
