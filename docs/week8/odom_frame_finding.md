# `/odom` Twist 坐标系判定

## 测量设置

- 日期：2026-11-17
- CSV：`logs/t2_frame.csv`
- 激励：`world_name:=auv_underwater`，`spawn_z:=-4.0`，`tau_z=2.0 N m`
- 采集：`duration=10 s`，脚本 `imu_odom_compare.py`
- 判定使用 `/odom` 四元数相邻帧求导得到的 `w_body` 与 `w_world`；IMU 列只作记录。

## 有效性门槛

| 指标 | 要求 | 实测 |
|---|---:|---:|
| `r_odom_z` RMS | `> 0.3 rad/s` | `0.243374 rad/s` |
| `mean(abs(pitch))` | `> 5 deg` | `13.064991 deg` |

有效性状态：第一项门槛未满足，本次测量不据此判定坐标系。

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
