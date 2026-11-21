# `/controller_state` 字段布局

消息类型：`std_msgs/msg/Float64MultiArray`。发布频率随控制周期，当前目标为 50 Hz。
数组长度固定为 14，字段索引是稳定接口，T9v2 按此顺序读值。

| 索引 | 字段 | 单位/取值 | 说明 |
|---:|---|---|---|
| 0 | `desired_yaw` | rad | 当前目标偏航角 |
| 1 | `yaw_est` | rad | `/odom` 姿态解算偏航角 |
| 2 | `yaw_error` | rad | wrap 后的目标误差 |
| 3 | `r_raw` | rad/s | T2 确认的世界系 `/odom.twist.angular.z` 原始值 |
| 4 | `r_filtered` | rad/s | T4 完成前等于 `r_raw`；之后为旋转至机体系并低通后的值 |
| 5 | `tau_z_cmd` | N m | 控制器发出的偏航力矩 |
| 6 | `tau_z_applied` | N m | 分配器反算的实际偏航力矩 |
| 7 | `force_z_cmd` | N | 控制器发出的垂向力 |
| 8 | `force_z_applied` | N | 分配器反算的实际垂向力 |
| 9 | `saturation_scale` | 0--1 | `/thrust_saturation`，两组中较小值 |
| 10 | `mode` | 0/1 | 0=cruise，1=avoidance；当前未接避障管理器，固定为 0 |
| 11 | `z_est` | m | 当前深度估计；T7 完成前为 `/odom` 真值 |
| 12 | `cloud_admit` | 0/1 | 云端准入标志；LLM bridge 尚未实现，当前固定为 0 |
| 13 | `actual_dt` | s | PID 当前周期使用的钳位后 odom 时间差 |

T5 只增加诊断数据通道，不改变控制律或增益。
