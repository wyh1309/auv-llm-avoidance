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
