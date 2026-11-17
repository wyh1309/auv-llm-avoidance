# T1 控制步长

## 实现

`depth_attitude_controller` 已从墙钟 `create_wall_timer` 改为绑定节点时钟的
`rclcpp::create_timer`。PID 的 `dt` 不再固定使用 `control_period_`，而是取相邻
`/odom` 消息 `header.stamp` 的仿真时间差，并钳位到：

```text
[0.5 * control_period_, 3.0 * control_period_] = [0.01, 0.06] s
```

odom 超时判断也使用 odom header 时间戳与仿真 `now()` 的差。实际 dt 通过
`RCLCPP_DEBUG` 输出，未提前创建 `/controller_state` 或 `actual_dt` 诊断字段。

## 实测

- world：`auv_underwater`
- 启动：`enable_controller:=true headless:=true`
- 日志：`logs/t1_actual_launch.log`
- `/odom` 时间戳：`logs/t1_odom_stamps.log`
- 样本数：337
- 间隔数：336
- `dt` 均值/中位数/RMS：`0.020000000 s`
- `dt` 最小/最大：`0.020000000 / 0.020000000 s`
- 启动、运行和 SIGINT 退出均无错误。

实测 dt 位于 `[0.01, 0.06] s` 内，控制器现在按仿真时间推进 PID 积分和微分项，
不再把墙钟 50 Hz 直接当作固定仿真步长。

## 结论

<!-- 留空，由人根据实现、RTF 和实测 dt 拍板。 -->
