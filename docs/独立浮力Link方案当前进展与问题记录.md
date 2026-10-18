# 独立浮力 Link 方案当前进展与问题记录

更新时间：2026-10-18

## 1. 目标

为 Gazebo Fortress / Ignition Gazebo 建立独立浮力 link，使官方 Buoyancy 系统只读取浮力专用几何体，而不读取 ROV 原有的障碍物碰撞几何。

目标参数：

- ROV 总质量：12 kg
- 重力：`12 × 9.81 = 117.72 N`
- 淡水密度：1000 kg/m³
- 目标排水体积：0.01224 m³
- 满浸没浮力：`1000 × 9.81 × 0.01224 = 120.0744 N`
- 理论净正浮力：2.3544 N，约为重力的 2%
- 浮心相对 `base_link`：`(0, 0, 0.02)`

## 2. 当前代码改动

### 2.1 `auv.xacro`

文件：

`src/auv_description/urdf/auv.xacro`

当前采用独立 link 结构：

```xml
<link name="buoyancy_link">
  <inertial>
    <mass value="0.01"/>
    <inertia ixx="1e-6" ixy="0" ixz="0"
             iyy="1e-6" iyz="0" izz="1e-6"/>
  </inertial>
  <collision name="buoyancy_volume_collision">
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <geometry>
      <cylinder radius="0.1" length="0.3896113006889597"/>
    </geometry>
    <surface>
      <contact>
        <collide>false</collide>
      </contact>
    </surface>
  </collision>
</link>
```

固定关节：

```xml
<joint name="joint_buoyancy" type="fixed">
  <parent link="base_link"/>
  <child link="buoyancy_link"/>
  <origin xyz="0 0 0.02" rpy="0 0 0"/>
</joint>
```

为防止 URDF 转换为 SDF 时固定 link 被合并，增加：

```xml
<gazebo reference="joint_buoyancy">
  <preserveFixedJoint>true</preserveFixedJoint>
</gazebo>
```

### 2.2 质量分配

浮力 link 质量从原来的 `1e-6 kg` 改为 `0.01 kg`。

为维持整机总质量 12 kg，`base_link` 质量从 `10.48 kg` 改为 `10.47 kg`：

```text
10.47 + 0.01 + 8 × 0.19 = 12.00 kg
```

当前 `base_link` 惯量数值仍为方案 B：

```text
Ixx = 0.0735
Iyy = 0.2187
Izz = 0.2545
```

浮力 link 的质量较小，暂未对整机惯量重新做平行轴定理修正。其影响相对整机惯量很小，但如果后续需要高精度动力学，应重新计算整机惯量。

### 2.3 原有机器人模型保留情况

当前没有删除或修改以下内容：

- `base_link` 原有 visual；
- `base_link` 原有 `body_cylinder` 碰撞体；
- `base_link` 惯性参数结构；
- 8 个推进器 link；
- 8 个推进器 fixed joint；
- 推进器 visual 和碰撞几何。

旧的 `base_link` 内浮力碰撞体已经删除，避免浮力几何同时挂在 `base_link` 上。

## 3. 浮力插件当前配置

文件：

`src/auv_description/worlds/auv_underwater.sdf`

当前使用官方 Buoyancy 系统：

```xml
<plugin filename="ignition-gazebo-buoyancy-system"
        name="ignition::gazebo::systems::Buoyancy">
  <graded_buoyancy>
    <default_density>1000.0</default_density>
    <density_change>
      <above_depth>1.2</above_depth>
      <density>1.0</density>
    </density_change>
  </graded_buoyancy>
  <enable>auv::buoyancy_link</enable>
</plugin>
```

含义：

- 水下密度为 1000 kg/m³；
- 水面以上密度为 1 kg/m³；
- 水面可视高度为 `z = 1.2 m`；
- 期望仅启用 `auv::buoyancy_link`。

水面目前只有 visual，没有实体碰撞体。之前使用过薄盒体作为水面碰撞挡板，后来已经删除，因为它会人为限制 ROV 上浮，不是真实的水空气界面。

## 4. 已完成的验证

### 4.1 体积计算

浮力圆柱参数：

```text
r = 0.1 m
L = 0.3896113006889597 m
```

计算：

```text
V = π × r² × L
  = π × 0.1² × 0.3896113006889597
  = 0.012240000000 m³
```

体积数值满足目标值。

### 4.2 Xacro 展开

执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run xacro xacro src/auv_description/urdf/auv.xacro > /tmp/auv_independent_001.urdf
```

验证结果：

- `buoyancy_link` 存在；
- `joint_buoyancy` 存在；
- joint 类型为 fixed；
- joint origin 为 `(0, 0, 0.02)`；
- 浮力 collision 没有 visual；
- 浮力 collision 的体积参数正确；
- `buoyancy_link` 质量为 `0.01 kg`；
- `base_link` 质量为 `10.47 kg`。

### 4.3 URDF 到 SDF 转换

执行：

```bash
gz sdf -p /tmp/auv_independent_001.urdf > /tmp/auv_independent_001.sdf
```

SDF 输出中确认存在独立 link：

```xml
<joint name='joint_buoyancy' type='fixed'>
  <parent>base_link</parent>
  <child>buoyancy_link</child>
</joint>

<link name='buoyancy_link'>
  <mass>0.01</mass>
  ...
</link>
```

这说明 `preserveFixedJoint` 在离线转换检查中生效，浮力 link 没有被合并到 `base_link`。

### 4.4 Gazebo 启动

当前环境可以正常完成：

- Gazebo Fortress GUI 启动；
- server 启动；
- robot_state_publisher 启动；
- ROV 成功生成；
- `auv::buoyancy_link` 目标配置被加载；
- 水面 visual 正常存在。

## 5. 当前失败现象

启动后通过以下话题追踪 ROV：

```bash
ign topic -e -t /world/auv_underwater/pose/info
```

实际观察到：

- ROV 没有稳定在水面附近；
- `z` 持续下降；
- ROV 最终自由下落，离开视野；
- 因此当前方案不能通过“位置稳定”验收。

之前使用 `enable>auv</enable>` 时，Buoyancy 能够产生明显浮力，但这会把整个模型下的碰撞几何纳入计算，无法证明排水体积严格为 `0.01224 m³`。

改为：

```xml
<enable>auv::buoyancy_link</enable>
```

后，ROV 自由下落，说明当前 Fortress 运行路径没有对这个独立 link 成功施加浮力。

## 6. 已排除和未排除的问题

### 已部分排除的问题

1. **浮力圆柱体积错误**

已排除。数学计算严格为 `0.01224 m³`。

2. **固定关节被离线 SDF 转换合并**

已部分排除。`gz sdf -p` 输出中存在独立 `buoyancy_link`。

3. **浮力 link 质量为 1e-6 kg 导致数值不稳定**

已处理。当前改为 `0.01 kg`，并提供完整 inertial 块。

### 尚未排除的问题

1. **运行时 spawn 路径和离线 SDF 转换路径行为不一致**

当前机器人通过 `ros_gz_sim create -topic /robot_description` 动态生成。离线 `gz sdf -p` 保留了 link，但运行时 Buoyancy 插件可能在动态实体加入时没有正确解析 `auv::buoyancy_link`。

2. **`collide=false` 是否被 Buoyancy 系统忽略或过滤**

该标签的目标是禁止障碍物碰撞，但 Fortress 6.18 的 Buoyancy 实现是否仍读取 `collide=false` 的碰撞体，需要通过最小测试进一步确认。

3. **固定关节 link 的浮力力传递**

浮力实际施加到 `buoyancy_link`，再通过 fixed joint 传递给 `base_link`。当前仍需确认 Fortress 物理引擎是否稳定支持这种极小质量 link 的浮力力传递。

4. **graded buoyancy 的动态实体支持**

官方 graded buoyancy 示例主要使用世界中预先存在的模型。当前 ROV 是运行时动态 spawn，可能存在插件目标解析时序问题。

## 7. 当前没有采用的方案

### 7.1 水面薄盒体

已删除。它可以阻止 ROV 漂出视野，但本质是人工碰撞挡板，不代表真实水空气界面，会掩盖浮力配置问题。

### 7.2 整个模型启用 Buoyancy

不作为最终方案。虽然可以观察到浮力，但 `base_link` 原碰撞体和推进器碰撞体可能被一起计算，无法保证有效排水体积为 `0.01224 m³`。

### 7.3 继续使用 1e-6 kg

不采用。该质量过小，容易造成 fixed joint 和物理引擎约束求解的病态问题。

## 8. 下一步建议

优先级从高到低：

1. 生成一个静态机器人 SDF，直接以 SDF 文件启动并检查 `auv::buoyancy_link`，排除动态 spawn 时序问题；
2. 使用最小化测试模型验证 `enable>model::link</enable>` 是否能对 fixed child link 施加浮力；
3. 临时将浮力 collision 的 `collide` 改为 `true` 做隔离测试，确认是否是碰撞过滤导致 Buoyancy 忽略；测试完成后恢复 `false`；
4. 如果官方插件仍不能只读取该 link，则使用自定义 Buoyancy 系统，直接按：

   ```text
   volume = 0.01224 m³
   center_of_volume = (0, 0, 0.02)
   density = 1000 kg/m³
   ```

   对 `base_link` 施加浮力；
5. 在浮力能够正确施加后，再增加 Hydrodynamics 或线性/二次阻尼，处理水面附近的上下振荡。

## 9. 当前结论

当前代码已经完成独立浮力 link 的结构改造和离线 SDF 结构验证，但 Gazebo Fortress 实际运行中 ROV 仍然自由下落，尚未达到验收要求。

目前不能认为“独立 `buoyancy_link` 方案已经在 Fortress 中生效”。下一步应优先解决运行时 Buoyancy 对独立 link 的识别/施力问题，而不是继续调整浮力体积或水面位置。
