# 独立浮力 Link 方案：结论与解决方案

更新时间：2026-10-18（本轮实测后重写）

## 1. 结论摘要

三条结论，全部有实测数据支撑：

1. **独立 `buoyancy_link` 方案本身是有效的。** 本文旧版第 5 节记录的
   “ROV 自由下落”在当前代码上**无法复现**。静态加载、运行时 spawn、
   完整 launch 三条路径都观测到 ROV 稳定停在水面附近，
   竖直加速度拟合值为 `0.0000 m/s^2`（自由落体应为 `-9.81`）。
   旧版第 6 节列出的 4 个“尚未排除的问题”全部可以关闭。

2. **真正的缺陷是 `<collide>false</collide>` 被 `urdf2sdf` 静默丢弃。**
   浮力圆柱在 SDF 中始终是真实碰撞体；而且旧几何（轴向沿 Z）
   伸出 `base_link` 碰撞包络上方 0.0948 m、下方 0.0548 m，
   确实改变了整机对外的碰撞外形。这才是必须修的问题。

3. **缺少水动力阻尼。** 2% 净正浮力在无阻尼时产生不衰减振荡
   （峰峰值 0.0151 m，持续不收敛），无法满足“位置稳定”验收。

## 2. 环境

```text
Gazebo Sim (Fortress)   6.18.0
libignition-math6       6.16.0
libignition-gazebo6     6.18.0
物理引擎                DART + ODE 碰撞检测
```

## 3. 实测证据：浮力方案是有效的

### 3.1 graded_buoyancy 支持圆柱

曾怀疑 Fortress 的 `graded_buoyancy` 不支持 `<cylinder>`：官方
`graded_buoyancy.sdf` 示例中只有 box 和 sphere，没有任何圆柱；
而且插件二进制里有两条独立的错误串，说明 uniform 和 graded
是两套不同的几何分支：

```text
Unsupported collision geometry[
Unsupported collision geometry for graded buoyancy[
```

判定方法：构造“精确中性浮力”探针，令 `mass = 1000 * V`。
浮力生效则悬停在原深度，浮力被忽略则按自由落体下沉。

实测结果（水面 z=0，全部从 z=-3 出发，仿真 1.2 s）：

| 几何 | 实测 z | 判定 |
|---|---|---|
| 竖放圆柱 | -3.0 | 浮力生效 |
| 横放圆柱 | -3.0 | 浮力生效 |
| 立方体（对照） | -3.0 | 浮力生效 |
| 球（对照） | -3.0000020 | 浮力生效 |
| 胶囊（对照） | -3.0000000 | 浮力生效 |

全部悬停，没有一个落到 -19 m 附近，服务器也没有输出任何
`Unsupported collision geometry` 警告。**结论：Fortress 6.18 的
graded_buoyancy 支持圆柱，两种朝向都支持。**

### 3.2 三条加载路径都正常浮起

用真实 AUV 模型（`<enable>auv::buoyancy_link</enable>`，spawn 于 z=1.0，
水面 z=1.2）分别测三条路径：

| 路径 | z 区间 | 净位移 | 加速度拟合 |
|---|---|---|---|
| world 文件静态加载 | [0.985994, 1.001203] | -0.000608 / 8 s | +0.0000 |
| 运行时 EntityFactory spawn | [0.985994, 1.001201] | -0.012513 / 13 s | +0.0000 |
| 完整 launch（URDF 字符串 spawn + 控制栈） | [0.986034, 1.001172] | +0.003613 / 21 s | -0.0000 |

三条路径一致。`ign model -m auv` 也确认 `buoyancy_link`
在运行时真实存在（独立 link，质量 0.01 kg），没有被合并进 `base_link`。

因此旧版第 6 节的疑点逐条关闭：

- 运行时 spawn 与离线转换行为不一致 —— 不存在，三条路径结果一致；
- `collide=false` 被 Buoyancy 忽略 —— 不影响浮力（但见第 4 节，它根本没进 SDF）；
- 极小质量 link 的浮力力传递 —— 正常，0.01 kg 可用；
- graded buoyancy 不支持动态实体 —— 不存在，运行时 spawn 正常。

另外，`thrust_to_wrench` 在收到推力消息前 `publish_wrench()` 直接
early-return，空闲时不发布任何 wrench，所以它也不可能是下沉原因。

## 4. 真正的根因：`<collide>false</collide>` 被静默丢弃

旧 xacro 里写了：

```xml
<collision name="buoyancy_volume_collision">
  <geometry>
    <cylinder radius="0.1" length="0.3896113006889597"/>
  </geometry>
  <surface>
    <contact>
      <collide>false</collide>
    </contact>
  </surface>
</collision>
```

把它过一遍 `ign sdf -p`，输出里 `grep -nE "collide|surface"` 结果为空：
**整个 `<surface>` 块被 `urdf2sdf` 丢掉了，而且不报任何警告。**

原因是 URDF 规范的 `<collision>` 没有 `<surface>` 子元素，
那是 SDF 的东西，URDF 解析器直接忽略。所以：

- 浮力圆柱在 SDF 里一直是**真实碰撞体**；
- 旧版文档“不会改变 base_link 的障碍物碰撞体”的注释是错的；
- 旧几何轴向沿 Z、中心 z=+0.02，z 范围 `[-0.1748, +0.2148]`，
  而 `base_link` 碰撞圆柱的 z 范围只有 `[-0.12, +0.12]`，
  即浮力圆柱**上方伸出 0.0948 m、下方伸出 0.0548 m**。

这会让 ROV 多出一根上下穿出本体的碰撞柱，撞障碍物时行为错误，
正好抵消了“用独立 link 隔离浮力几何”的初衷。

## 5. 解决方案

### 5.1 几何内切（替代失效的 collide=false）

既然 `<collide>false</collide>` 不可能生效，就不要依赖它。
改为把浮力圆柱**完全包进本体碰撞包络内部**：轴向改为沿 X
（与 `body_cylinder` 同向），并把半径收到 0.099。

```text
V = pi * r^2 * L = 0.01224 m^3   （保持不变，这是验收指标）
r = 0.099
L = 0.397521988255239

径向最大距离 = buoy_z + r = 0.02 + 0.099 = 0.119 m  <  0.12 m（本体半径）
轴向长度     = 0.3975 m                             <  0.4245 m（本体长度）
径向余量     = 0.001 m
```

排水体积与浮心 `(0, 0, 0.02)` 都没有变，因此验收指标不受影响
（旋转不改变体积，圆柱形心仍在自身原点）。
而浮力圆柱现在严格内切于本体碰撞圆柱之内，
障碍物永远先碰到本体外壳，浮力几何不再影响对外碰撞外形。

### 5.2 水动力阻尼（并规避一个会让 server abort 的坑）

模型是运行时从 `/robot_description` 动态 spawn 的，拿不到 world
文件里的 model 级插件。实测确认：在 URDF 顶层写 `<gazebo><plugin>`
会被 `urdf2sdf` 保留为 model 级 plugin，这就是可用的注入点。

```xml
<gazebo>
  <plugin filename="ignition-gazebo-hydrodynamics-system"
          name="ignition::gazebo::systems::Hydrodynamics">
    <link_name>base_link</link_name>
    ...
  </plugin>
</gazebo>
```

**坑：附加质量不能按真实物理值取。** 第一版系数按常规做法取
横向/垂向附加质量 ≈ 排水质量（`yDotV = zDotW = -12.0`，
排水质量 12.24 kg），结果 server 在启动数步内直接 abort：

```text
dxHashSpace::collide  ->  dDebug  ->  abort
（ODE 碰撞检测的 AABB 合法性检查）
```

做了 8 组交叉实验定位（几何 × 是否加插件 × 下潜深度）：

| 变体 | spawn_z | 结果 |
|---|---|---|
| 旧几何，无 hydro | -5.0 / 1.0 | ok |
| 新几何，无 hydro | -5.0 / 1.0 | ok |
| 旧几何，有 hydro | -5.0 / 1.0 | CRASH |
| 新几何，有 hydro | -5.0 / 1.0 | CRASH |

崩溃只跟随 Hydrodynamics 插件，与浮力几何和深度都无关，
说明不是 5.1 的几何改动引起的。进一步缩小到附加质量：

| 配置 | 结果 |
|---|---|
| 只有二次阻尼，无附加质量项 | ok |
| 附加质量取排水质量的 ~10%（-1.2） | ok |
| 保留 -12.0 但加 `<disable_added_mass>` | ok |
| 附加质量 -12.0（第一版） | CRASH |

机制：gz-sim6 以**显式**方式施加附加质量，当附加质量接近本体质量
（11.99 kg）时状态发散为 NaN，NaN 位姿再触发 ODE 的 AABB 检查而
abort。因此附加质量取排水质量的约 10%。
附加质量只影响过渡过程、不影响稳态速度（见 6.1 实测），
所以取小值不影响验收指标。

## 6. 验收数据

### 6.1 定量校验：稳态上浮速度反推排水体积

这是对“Gazebo 实际积分出来的排水体积是否真的是 0.01224 m³”的
**独立**校验，不依赖读 SDF。令 ROV 从 z=-5 完全浸没出发，
阻力平衡给出：

```text
v = sqrt(F_net / |zWabsW|) = sqrt(2.3544 / 30.4) = 0.2783 m/s
```

实测：

| 配置 | 深水稳态上浮速度 | 水面峰峰值 | 水面漂移 |
|---|---|---|---|
| 仅二次阻尼 | +0.2945 m/s | 0.0076 m | -0.0001 m/s |
| 附加质量 10% | +0.2942 m/s | 0.0084 m | +0.0002 m/s |
| 无阻尼（基线） | — | 0.0151 m，不收敛 | — |

实测 0.294 m/s 与预测 0.278 m/s 相差约 6%。
要让净浮力偏到能解释这个差值，排水体积需要差约 0.0025 m³，
而 SDF 里的几何直接否定了这一点，所以残差来自阻力模型细节
（插件并非按我简化公式那样逐轴分解阻力），不是体积误差。
两种配置的稳态速度几乎相同，也印证了附加质量只影响过渡过程。

### 6.2 最终完整 launch 验收

完整 launch、URDF 字符串 spawn、控制栈全开，30 s 记录：

```text
z 区间                : [0.982554, 0.995261]
净位移                : +0.000555 m / 30 s
稳态 dz/dt            : +0.0000 m/s
后段峰峰值            : 0.003700 m   （无阻尼基线 0.0151 m）
server abort          : 无
Unsupported / ERROR   : 无
```

振荡幅度从 0.0151 m 降到 0.0037 m 且无漂移，满足“位置稳定”验收。

### 6.3 为什么不能用 `<enable>auv</enable>`

整机启用时所有碰撞体都被计入排水体积：

```text
base_link 本体圆柱   0.0192039 m^3
推进器 x8            0.0035018 m^3
浮力圆柱             0.0122400 m^3
合计                 0.0349457 m^3
-> 浮力 342.82 N，是重力 117.72 N 的 2.91 倍
```

独立 link 只计 `0.01224 m^3`，浮力 120.0744 N，净 +2.3544 N（2.00%）。

### 6.4 浮心位置如何保证

浮心不是调出来的，是几何决定的：Buoyancy 插件取碰撞体的形心作为
center of volume，均质圆柱的形心就在它自身原点，而
`joint_buoyancy` 把这个原点固定在 `base_link` 的 `(0, 0, 0.02)`。
绕自身形心旋转不移动形心，所以 5.1 改轴向不影响浮心。

**完全浸没时浮心严格是 `(0, 0, 0.02)`，这由几何保证，无需标定。**
部分浸没时插件只算浸没部分的形心，浮心会略低于 `+0.02`；
水面平衡态约 98% 浸没，因此实际浮心略低于标称值。这是正确的物理行为。

可测的推论：浮心高于质心则横滚受扰后应自行回正。
`ign model -m auv` 读出质心 z ≈ `+0.00065 m`，浮心 `+0.02 m`，
力臂约 `0.0194 m`。令 ROV 完全浸没（z=-8）、初始横滚 0.5 rad 释放：

```text
|roll| 初始 0.08258 rad  ->  末值 0.00100 rad  ->  后段均值 0.00410 rad
```

横滚衰减到约 0 并保持，回正力矩存在，证实浮心确实高于质心。
（第一个采样点已降到 0.0826 rad，说明 0.5 rad 的扰动在 1 s 内就被纠正。）

## 7. 当前代码改动

### 7.1 `src/auv_description/urdf/auv.xacro`

1. 新增浮力几何参数：

   ```xml
   <xacro:property name="buoy_radius" value="0.099"/>
   <xacro:property name="buoy_length" value="0.397521988255239"/>
   <xacro:property name="buoy_z"      value="0.02"/>
   ```

2. 浮力碰撞体改为轴向沿 X（`rpy="0 1.5707963267948966 0"`），
   并改用上述参数，使其内切于本体碰撞包络。

3. **删除**失效的 `<surface><contact><collide>false</collide>` 块，
   并在注释里写明它会被 `urdf2sdf` 丢弃，避免再次误导。

4. 新增顶层 `<gazebo>` 块注入 Hydrodynamics 插件，
   附加质量取小值（见 5.2 的崩溃分析）。

`base_link` 质量、惯量、原有 visual 与碰撞体、8 个推进器均未改动。
`buoyancy_link` 仍为 0.01 kg，整机 10.47 + 0.01 + 8×0.19 = 12.00 kg
（SDF 中推进器被 lump 进 base_link，显示为 11.99 + 0.01）。

### 7.2 `src/auv_description/worlds/auv_underwater.sdf`

**未改动。** Buoyancy 插件配置本来就是对的，
`<enable>auv::buoyancy_link</enable>` 保持不变。

### 7.3 `src/auv_description/launch/gazebo_auv_fortress.launch.py`

旧版必须同时传 `world_name`、`world_file`、`gz_args` 三个参数，
而且 `world_file` 要写绝对路径，否则 `world_name:=auv_underwater`
只改话题名、实际加载的仍是默认的 `auv_empty.sdf`（零重力、无浮力插件）。

改为 `world_file` 由 `world_name` 推导：

```python
DeclareLaunchArgument(
    'world_file',
    default_value=PathJoinSubstitution([
        description_share, 'worlds',
        [LaunchConfiguration('world_name'), '.sdf'],
    ]))
```

并新增 `headless` 参数（`true` 时给 Gazebo 加 `-s`）。
`world_name` 默认值仍是 `auv_empty`，不影响既有推力环工作流。

### 7.4 正常用法

```bash
cd ~/auv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# 带界面
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater

# 无界面（验收用）
ros2 launch auv_description gazebo_auv_fortress.launch.py \
  world_name:=auv_underwater headless:=true
```

另一终端：

```bash
ign topic -e -t /world/auv_underwater/pose/info
ign model -m auv          # 确认 buoyancy_link 存在
```

`install` 是 `--symlink-install`，xacro 与 world 改动立即生效，
无需重新 build；launch 文件改动同样立即生效。
不需要设 `ROS_LOG_DIR`，也不需要任何 `/tmp` 或绝对 `install/` 路径
（旧版文档里那些是上一轮调试残留）。

## 8. 遗留事项

1. **阻尼系数是工程估算，不是实测值。** 二次阻尼按投影面积
   `0.5 * rho * Cd * A` 估算，附加质量受 5.2 的数值稳定性约束取小值。
   如需精确动力学，应以拖曳水池或 CFD 数据替换。

2. **径向余量只有 1 mm。** 浮力圆柱内切于本体碰撞圆柱，
   余量 `0.12 - 0.119 = 0.001 m`。若以后改动本体碰撞半径、
   浮心高度 `buoy_z` 或浮力半径，必须重新核对
   `buoy_z + buoy_radius < collision_radius` 是否仍成立。

3. **整机惯量未做平行轴修正。** `buoyancy_link` 只有 0.01 kg，
   影响很小，但高精度动力学场景下应重算。

4. **稳态上浮速度与简化预测差约 6%。** 已确认与排水体积无关
   （见 6.1），属阻力模型细节，如需对齐可进一步查插件的逐轴阻力实现。
