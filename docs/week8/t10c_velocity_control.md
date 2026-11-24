# T10c 速度与转向闭环

## 实施

- `/odom.twist.linear.x/y` 已按 T10c 第 0 步判定为机体系速度，并在控制器中逆旋转反馈。
- `vel_mode=velocity` 使用逐轴二次阻力前馈加 PI；`vel_mode=force` 保留旧开环力指令。
- `yaw_mode=angle` 保留原角度律；实验中动态切换到 `yaw_mode=rate`，使用二次阻力前馈加 PI。
- `/controller_state` 保留原 14 列，并追加 `vx_cmd,vx_meas,vy_cmd,vy_meas,wz_cmd,wz_meas` 六列。
- 指令钳位由 `v_max=0.6`、`wz_max=0.5` 控制，钳位状态记录在 `mode`；执行器饱和仍以 `saturation_scale` 单独记录。

## T10c 实测

实验脚本：`src/auv_control/scripts/measure_t10c.py`。启动参数为 `spawn_z=-8.0`、`headless=true`，数据见 `logs/t10c/t10c.csv`，汇总见 `logs/t10c/summary.csv`。

| 判据 | 实测 | 结果 |
|---|---:|---|
| `vx` 稳态误差 `<0.05 m/s` | `0.00711 m/s` | PASS |
| `wz` 稳态误差 `<0.05 rad/s` | `0.12517 rad/s` | FAIL |
| 置零后 `vx` 收敛 `<0.05 m/s` | `0.02107 m/s` | PASS |
| `saturation_scale >=0.9` 全程 | 最小 `1.00000`，均值 `1.00000` | PASS |

`z` 范围为 `[-8.0130,-7.9534] m`，全程满足深水窗口；控制器参数服务确认记录为 `accepted yaw_mode=rate`。本轮 T10c 尚未全通过，未据此关闭验收；yaw rate 稳态误差需由后续整定处理，当前不自行改动人指定的初值。
