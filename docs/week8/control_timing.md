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

### 新旧定时器区分验证

临时在控制器回调中累计 500 次调用，并用回调时的仿真时间计算调用频率；测完后已
移除探针。两次均使用 `auv_underwater`、`headless:=true`、控制频率 50 Hz：

| 定时器 | 500 次调用覆盖的仿真时间 | 每仿真秒调用次数 |
|---|---:|---:|
| `rclcpp::create_timer`（当前实现） | `9.978 s` | `50.110243` |
| `create_wall_timer`（临时对照） | `11.332 s` | `44.122838` |

旧 timer 的对照运行隐含 RTF 约 `50 / 44.122838 = 1.1335`；因此旧调用次数会随
RTF 改变，而新 timer 保持在控制频率附近。此前仅观察 `/odom` 的 `dt=0.02 s`
不能区分新旧实现，因为 odom 本身按仿真时间固定 50 Hz 发布。

为使绑定仿真时钟的 timer 真正运行，补充了唯一一条 Gazebo→ROS `/clock` bridge；
本环境原先只有 Gazebo 侧 root clock，没有 ROS `/clock` publisher。

## 结论

<!-- 留空，由人根据实现、RTF、调用频率和实测 dt 拍板。 -->

## L1 当前环境复测（2026-11-21）

一次性脚本 `src/auv_control/scripts/measure_l1_timing.py` 在单次
`world_name:=auv_underwater spawn_z:=-8.0 enable_controller:=true headless:=true`
运行中同步测 `/odom`、`/clock`、Gazebo stats 和 `/odom.header.stamp`。原始结果保存在
`logs/l1_measure/`。

| 量 | 实测 |
|---|---:|
| `/odom` 墙钟接收频率 | `48.530 Hz`（窗口范围 `48.313--49.399 Hz`） |
| `/clock` 墙钟接收频率 | `969.884 Hz` |
| RTF | `0.966859` |
| odom 样本/间隔 | `660 / 659` |
| odom 仿真时间间隔 | 均值/最小/最大均为 `0.020000 s` |
| 控制器实际使用 `dt=clamp(odom_dt,0.01,0.06)` | 均值/最小/最大均为 `0.020000 s` |
| 被钳位间隔数 | `0` |

因此当前这次轻载运行中 odom 仿真时间戳连续，没有仿真帧间隔缺口；墙钟侧约
48.5 Hz 是 RTF 约 0.967 下的观测速率。按任务单当前判据，本次数据满足
`actual_dt=0.02±0.002 s` 且无仿真时间戳掉帧，新增代码改动可以跳过。仓库现有
T1 实现（仿真时钟 timer + odom 时间戳 dt）保持不动；该复测不代表启用 GPU lidar
或重负载跑批时仍无掉帧，需在 T8/T18 场景复测。

备注：`RCLCPP_DEBUG` 没有在本次 launch 默认 logger 设置下输出；实际 `dt` 是依据
同一控制器源码中的 `clamp(odom_dt_,0.01,0.06)`，对同步捕获的 odom 时间戳逐间隔
重算，未伪称为 debug 日志直接读数。
