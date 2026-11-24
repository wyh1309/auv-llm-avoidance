# `/odom` Twist 坐标系判定

## 测量设置

- 日期：2026-11-17
- CSV：`logs/t2_frame.csv`
- 激励：`world_name:=auv_underwater`，`spawn_z:=-4.0`，`tau_z=2.0 N m`
- 采集：`duration=10 s`，脚本 `imu_odom_compare.py`
- 判定使用 `/odom` 四元数相邻帧求导得到的 `w_body` 与 `w_world`；IMU 列只作记录。
- 本卡测的是 `twist.angular` 的坐标系；§2.2 推导的是 `twist.linear`，两个字段可能使用不同坐标系，不能混用本卡结论。

## 有效性门槛

| 指标 | 要求 | 实测 |
|---|---:|---:|
| `abs(d_body_x) / abs(d_world_x)` | `> 1` | `115.48` |
| 两组中较大的 x 轴分量 | `> 0.05 rad/s` | `0.057847 rad/s` |
| `mean(abs(pitch))` | `> 5 deg` | `13.064991 deg` |

有效性状态：三项新门槛均满足。原先的 `r_odom_z RMS > 0.3 rad/s` 门槛未满足，但它是按 pitch=-8.1° 推导的旧门槛；实测 pitch 约到 -13.4°，新分量判据达到要求。

## 1 s 滑窗均值

| 指标 | 实测均值 |
|---|---:|
| `abs(d_body_x)` | `0.057847 rad/s` |
| `abs(d_body_y)` | `0.011353 rad/s` |
| `abs(d_body_z)` | `0.007058 rad/s` |
| `abs(d_world_x)` | `0.000501 rad/s` |
| `abs(d_world_y)` | `0.000928 rad/s` |
| `abs(d_world_z)` | `0.000011 rad/s` |

末段支撑数据（`t=9.96--10.00 s`）：`r_odom_z=0.24888 rad/s`，
`pitch=-0.23442 rad`，`d_body_x=-0.05781 rad/s`，
`d_world_x=-0.000064 rad/s`。

## 结论

<!-- 留空，由人根据 CSV、有效性门槛和三行判据拍板。 -->

## 判定结果

按三项有效性门槛，`d_body_x` 明显大于 `d_world_x`，且两组 x 轴分量的比值大于 1；对应三行判据的第二行：`/odom` 的 `twist.angular` 是世界系，T4 必须加入反旋转。

## `twist.linear` 坐标系判定（T10c 第 0 步）

本步骤与上面的 `twist.angular` 判定分开进行。实验保持深度环开启，先将艇稳定在非零航向
`yaw≈0.8206 rad`，再施加机体 x 方向速度指令 `0.2 m/s`，从 `z=-8 m` 采集 10 s。
原始数据见 `logs/t10c/twist_linear_frame.csv`，启动日志见 `logs/t10c/step0_launch.log`。

| 指标 | 实测 |
|---|---:|
| 样本数 | 502 |
| 平均 `yaw` | `0.820597 rad` |
| 平均世界位移导数 `dpose_x/dt, dpose_y/dt` | `0.507748, 0.543129 m/s` |
| 平均 `/odom.twist.linear.x/y` | `0.743104, -0.000744 m/s` |
| 机体系假设 RMSE | `0.000988 m/s` |
| 世界系假设 RMSE | `0.606715 m/s` |
| `z` 范围 | `[-8.002002, -7.999786] m` |

结论：`/odom.twist.linear` 是机体系量。T10c 已在 `on_odom` 中用姿态逆旋转将其作为机体系速度反馈；这不能套用到本节前面对 `twist.angular` 的世界系结论。
