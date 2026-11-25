# T10c 速度与转向闭环

## 实施

- `/odom.twist.linear.x/y` 已按 T10c 第 0 步判定为机体系速度，控制器直接使用该机体系量，不再重复旋转。
- `vel_mode=velocity` 使用逐轴二次阻力前馈加 PI；`vel_mode=force` 保留旧开环力指令。
- `yaw_mode=angle` 保留原角度律；实验中动态切换到 `yaw_mode=rate`，使用二次阻力前馈加 PI。
- `/controller_state` 保留原 14 列，并追加 `vx_cmd,vx_meas,vy_cmd,vy_meas,wz_cmd,wz_meas` 六列。
- 指令钳位由 `v_max=0.6`、`wz_max=0.5` 控制，钳位状态追加记录为 `/controller_state[20] cmd_clamped`；既有 `mode` 字段语义保持不变，执行器饱和仍以 `saturation_scale` 单独记录。
- T10c-diag 后 append-only 增加 roll/pitch、横滚俯仰命令/实际力矩及 `p_body_filtered/q_body_filtered`，数组总长 29；`step_logger.py` 原有字段索引不变。

## T10c 实测

实验脚本：`src/auv_control/scripts/measure_t10c.py`。启动参数为 `spawn_z=-8.0`、`headless=true`；先保持 `desired_yaw=0.8 rad`，再进行 surge 阶跃。数据见 `logs/t10c/t10c.csv`，汇总见 `logs/t10c/summary.csv`。

| 判据 | 实测 | 结果 |
|---|---:|---|
| `vx` 稳态误差 `<0.05 m/s` | `0.00587 m/s` | PASS |
| `vx` 调节时间 `<8 s` | `0.813 s` | PASS |
| `wz` 稳态误差 `<0.05 rad/s` | `0.39214 rad/s` | FAIL |
| 置零后 `vx` 收敛 `<0.05 m/s` | `0.02136 m/s` | PASS |
| `saturation_scale >=0.9` 全程 | 最小 `0.97859`，均值 `0.99996` | PASS |

`z` 范围为 `[-8.0050,-7.8834] m`，全程满足深水窗口；控制器参数服务确认记录为 `accepted yaw_mode=rate`。CSV 共 `1593` 个数据行，`wc -l` 为 `1594`，与 summary 一致；状态行长度为 21，CSV 行长度为 34。

上述是历史 5b0ece3 配置的结果。本轮分支 B 授权递减速度环后，当前配置为 `surge_vel=(kp=2.5,ki=0.625)`、`sway_vel=(kp=3.75,ki=1.0)`；T10c 仍未全通过，当前实测见 `docs/week8/t10c_roll_instability.md` 与 `logs/t10c_final/`。本轮状态数组长 29，常规测量 CSV 为 42 列。

## yaw-rate 稳态诊断

B 段末 2 s 的实测为：

| 量 | 实测 |
|---|---:|
| `tau_z_cmd` 均值 | `0.74307 N m` |
| `tau_z_applied` 均值 | `0.74082 N m` |
| `wz_meas` 均值 | `-0.09214 rad/s` |
| 由均值形式计算的 `tau_applied / wz^2` | `87.26` |

`tau_z_cmd` 没有贴着控制器 `yaw_rate.out_max=±5.0`，且 command/applied 基本一致，因此本轮数据不支持“控制器侧 ±5 限幅造成稳态误差”这一解释。B 段未形成稳定的正向 `wz=0.3 rad/s`，所以 `87.26` 不是有效的稳态 `nRabsR` 标定值，只能作为异常现象记录；不据此改增益或水动力系数。

## 本轮修正

`twist.linear` 已确认是机体系，本轮移除了重复逆旋转；`mode` 恢复原语义，并将指令钳位标志追加为 `/controller_state[20] cmd_clamped`。本轮 T10c 仍未全通过，yaw-rate 段需要后续单独定位。

## 已知待办

`z_rate_` 目前直接使用 `/odom.twist.linear.z`。该字段已确认是机体系量，在俯仰非零时与世界系 `dz/dt` 可能有偏差；GATE-1 的 pitch 稳态约为 `-0.042 deg`，当前影响可忽略。本卡不改动这一既有深度环路径。
