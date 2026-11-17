# T0b 推进器推力标定核查

## 测量设置

- 日期：2026-11-17
- world：`auv_underwater`
- 启动：`enable_controller:=false headless:=true`
- 未修改 xacro 物理参数
- yaw 实验：`/cmd_wrench` 发布 `torque.z=2.0 N m`
- 平移交叉实验：`/cmd_wrench` 发布 `force.x=12.0 N`

## 假设

待验证假设是 Thruster 插件的速度环跟不上目标转速：输入约 `10.1 N`
按 `Ct=0.005`、`rho=1000 kg/m^3`、`D=0.06 m` 反解得到

```text
omega_target = sqrt(10.1015 / (0.005 * 1000 * 0.06^4))
             = 394.83 rad/s
```

若实际转速约为 `154 rad/s`，则可解释约 6.6 倍的力矩差。

## 实测结果

### Propeller 角速度

从 `/world/auv_underwater/state` 中读取 `thruster_1_prop` 实体的角速度向量。
一次稳定样本为：

```text
(582.134, 808.948, 94.0561) rad/s
```

向量模长：

```text
1001.06 rad/s
```

该值明显高于 `394.83 rad/s`，不是 `154 rad/s`，因此“速度环跟不上导致推力缩水”的假设不成立。

### Force-x 交叉验证

发布：

```text
force.x = 12.0 N
```

在水下阶段读取 `/odom.twist.twist.linear.x`，末段 100 个样本均值：

```text
v_x = 0.884975 m/s
```

按 `xUabsU=-15.3` 反解的理论稳态速度：

```text
sqrt(12.0 / 15.3) = 0.885662 m/s
```

实测与理论相符，说明推进器的平移推力没有整体缩水。

## 结论

T0b 的诊断假设不成立：推进器速度环没有表现出低转速，且 `force.x=12 N`
的平移响应符合水动力阻尼模型。当前 yaw 响应约 `0.244 rad/s` 的原因不能归因于
“推进器推力整体缩水 6.6 倍”。下一步应查 yaw 推进器的轴方向、符号、力矩几何
或 yaw 观测链；本卡不修改 xacro 物理参数。
