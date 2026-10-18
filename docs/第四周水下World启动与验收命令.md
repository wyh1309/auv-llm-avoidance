# 第四周水下 World 启动与验收命令

## 1. 构建并加载环境

```bash
cd /home/yihan/auv_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select auv_description
source install/setup.bash
```

## 2. 启动水下 World

```bash
cd /home/yihan/auv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ROS_LOG_DIR=/tmp/ros-log ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater \
  world_file:=/home/yihan/auv_ws/install/auv_description/share/auv_description/worlds/auv_underwater.sdf \
  gz_args:="-r -v 3 /home/yihan/auv_ws/install/auv_description/share/auv_description/worlds/auv_underwater.sdf"
```

无界面启动：

```bash
ROS_LOG_DIR=/tmp/ros-log ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater \
  world_file:=/home/yihan/auv_ws/install/auv_description/share/auv_description/worlds/auv_underwater.sdf \
  gz_args:="-s -r -v 3 /home/yihan/auv_ws/install/auv_description/share/auv_description/worlds/auv_underwater.sdf"
```

## 3. 检查 World 和节点

```bash
ros2 node list
ros2 topic list -t | grep -E '/cmd_vel|/thruster_[1-8]/thrust'
ign topic -l | grep -E '/world/auv_underwater/(pose/info|wrench|wrench/persistent|wrench/clear)'
```

确认重力与浮力插件实际加载：

```bash
grep -nE 'gravity|Buoyancy|uniform_fluid_density' \
  /home/yihan/auv_ws/install/auv_description/share/auv_description/worlds/auv_underwater.sdf
```

## 4. 发送推力并检查运动

终端 B：

```bash
cd /home/yihan/auv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ROS_LOG_DIR=/tmp/ros-log ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

终端 C：

```bash
ros2 topic echo /thruster_1/thrust
ign topic -e -t /world/auv_underwater/wrench/persistent -n 1
ign topic -e -t /world/auv_underwater/pose/info -n 1
```

预期：至少一路推进器推力非零，persistent wrench 的目标为 `auv` / `MODEL`，模型 pose 发生变化。

## 5. 检查停止后的清除

先在终端 C 启动监听：

```bash
ign topic -e -t /world/auv_underwater/wrench/clear
```

保持监听运行，然后在终端 B 按 `Ctrl-C` 停止 `/cmd_vel`。等待约 `0.5 s`，应收到：

```text
name: "auv"
type: MODEL
```

不要在停止推力后才启动监听，Ignition Transport 不会回放已经发送的历史消息。

## 6. 退出与残留进程检查

关闭 launch 后检查：

```bash
ps -ef | grep -E 'ign gazebo|gz sim|thrust_to_wrench|thruster_allocator|parameter_bridge' | grep -v grep
```

该命令无输出时，才启动下一次仿真，避免多个 Gazebo 实例污染验收结果。

当前水下 World 使用 Fortress 官方 Buoyancy 插件。该插件按 collision 几何计算排水体积，暂不支持手动指定 `0.01224 m^3` 和 `CoV=(0, 0, 0.02)`。
