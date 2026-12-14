# robot_common_launch

跨机器人共用的 launch 入口、xacro 映射，以及 **machine profile**（任意路径的 YAML，经 `robot_profile:=` 传入）加载与合并逻辑。

下游 launch（可视化、`controller_manager`、各控制器包）通过本包 API 生成 `robot_description` / planning URDF，并合并 profile 与 CLI 参数。

## 机制概览

```text
ros2 launch … robot_profile:=/path/to/profile.yaml  [+ CLI args]
        │
        ▼
 load_robot_profile / normalize_robot_profile
        │
        ▼
 build_xacro_mappings  或  build_visualization_xacro_mappings
        │
        ▼
 xacro → robot_description / planning URDF
```

实现入口（[`launch_arg_utils.py`](robot_common_launch/common/launch_arg_utils.py)）：

- `load_robot_profile` / `normalize_robot_profile`
- `build_xacro_mappings`（ros2_control / planning）
- `build_visualization_xacro_mappings`（纯 RViz，见 [`launch_utils.py`](robot_common_launch/common/launch_utils.py)）

任何 launch 只要声明并转发 `robot_profile`（例如 `create_robot_profile_launch_arguments()`），都会走同一套机制；**不依赖**某一部署仓库的交互脚本。

## 合并优先级

**Launch CLI > `robot_profile` YAML > xacro 默认值**

| YAML 段 | 随 `robot_profile:=` | 说明 |
|---------|----------------------|------|
| `platform` | 始终 | 底盘 / 双臂套件 / `variant` / `chassis_joints_movable` 等 → xacro |
| `kinematics.mdh` | 始终 | 本机机械臂标定 → xacro；由机型决定是否使用 |
| `defaults.end_effectors` | 仅 `use_profile_eef:=true`（默认） | 末端类型；可被 CLI 关掉以改用 `type` / `left_type` / `right_type` |
| `hardware.left_ft/right_ft` | 始终 | 力传感器；**不受** `use_profile_eef` 影响 |
| `defaults.tcp_offset` | 始终 | 虚拟 tip 偏移；注入前做表达式求值 |
| `hardware` | 仅 `hardware:=real` | 真机参数（串口、`arm_ctrl_mode`、`*_dyn_param` 等） |
| `control.patch` | 始终 | 深合并进 ros2_control 配置 |

### Profile schema（包约定）

```yaml
platform:
  chassis: <key>
  arms: <key>                 # 双臂套件（机型相关；对应 {key}_description 或带 _vN 后缀）
  variant: <key>
  chassis_joints_movable: "true"|"false"

kinematics:
  mdh:
    arm: []                   # 无侧别独立单臂
    left: []                  # 左臂
    right: []                 # 右臂

defaults:
  end_effectors:
    type: <eef_key>            # 对称；或 left / right 分写
  ft:
    type: <ft_key>             # none | kwr75_485 | kwr75_usb；或 left / right
  tcp_offset:
    xyz: "0 0 0"               # metres；或 left_xyz / right_xyz
    rpy: "0 0 0"               # radians；或 left_rpy / right_rpy

hardware:
  arm_ctrl_mode: position
  # usb_* / *_dyn_param / …

control:
  patch:
    <controller_name>:
      ros__parameters: { … }
```

MDH 字段可选；省略或填 `[]` 时不传入覆盖值。每行按
`[alpha_deg, a_mm, d_mm, theta_deg]` 填有限数值，单位为度、毫米、毫米、度，对应
`Rx(alpha) Tx(a) Rz(theta) Tz(d)` 的 modified DH 约定。`theta_deg` 是关节参考位置的角度，
不是运行时关节读数。

common 层只校验并传递表格，不限定行数，也不自动在单臂、左臂和右臂之间回退。
由支持 MDH 的模型按实际臂实例选择字段、校验行数并决定如何应用参考角；若一个实例同时匹配
无侧别表和侧别表，应由消费端报配置冲突。

`end_effectors` / `ft` / `tcp_offset` 均支持对称键（`type` 或 `xyz`+`rpy`）展开到左右；缺侧回退对称值。

### `tcp_offset` 表达式

经 mappings 传入的字符串 **不会**被 xacro 二次求值。本包在写入 mappings 前预处理：

- 允许：`${PI/2}`、`pi/2`、`radians(90)`、纯数字
- 安全符号：`pi` / `PI` / `radians`
- 求值失败则报错，不静默写入 URDF

选用虚拟 tip 时，还需在 `control.patch`（或控制器参数）中设置 `left_ee_frame` / `right_ee_frame`（例如 `left_tcp_offset`）。

## ros2_control 配置合并（`load_robot_config`）

控制器参数由 [`robot_utils.load_robot_config`](robot_common_launch/common/robot_utils.py) 组装，OCS2 / `controller_manager` launch 都会走这里。

### 合并顺序

```text
common.yaml
  → compliance.yaml         # opt-in：config/ros2_control/compliance.yaml（见下节）
  → <type>.yaml / ros2_controllers.yaml
  → {variant}.yaml          # opt-in：config/ros2_control/<variant>.yaml
  → {hardware}.yaml         # opt-in：config/ros2_control/<hardware>.yaml（如 isaac.yaml）
  → EEF compose（如有）
  → control.patch（profile）
```

- **variant** 来自 launch `variant:=` 或 profile `platform.variant`
- **hardware** 来自 launch `hardware:=`（见下表）；并可触发 `{hardware}.yaml` overlay
- 对应 YAML **仅当文件存在时**才深合并；没有文件则为空操作（不影响未声明 overlay 的机器人）
- 后写入覆盖先写入的同名键（list / 标量整段替换；dict 递归 merge）
- 任一 overlay / compose / patch 生效时会写出临时 merged YAML 供 `ros2_control_node` 使用

与上文 profile 段里的 `hardware:`（真机串口、`arm_ctrl_mode` 等 → xacro）**不是同一层**：后者只在 `hardware:=real` 时注入 xacro；此处 `{hardware}.yaml` 改的是 **控制器 claim / 参数**。

### `compliance.yaml`：柔顺控制参数单独成文件

`config/ros2_control/compliance.yaml` 与 `common.yaml` 走同一套机制：只在文件存在时加载，
接在 `common.yaml` 之后、主配置之前，所以优先级是 **`common` < `compliance` < 主配置**。

**为什么单独拆一个文件**：柔顺（`fsm_command=5`）的参数有 70 多个，但绝大多数机型用不到，
而 `common.yaml` 是所有机型共用的。梅进 `common.yaml` 会让每个机型的配置里都躺着几十行
没人看的 `compliance_*`；单独成文件后，只有需要力控的机型放一份，其余机型无文件即无操作。

两条加载路径都要打补丁，否则“合并后的配置”和“实际下发的配置”会不一致：

| 路径 | 位置 | 作用 |
|------|------|------|
| 合成链 | `robot_utils.load_robot_config` | 写出临时 merged YAML 时吃到 compliance 段 |
| 静态叠加 | `controller_manager_setup._build_ros2_control_node_parameters` | 不合成时作为额外 `node_parameters` 文件叠加 |

两者都会在启动日志里打印实际加载的路径（`[INFO] Loaded compliance config: ...`），
便于确认到底吃了哪一份。

### 参数 YAML 写出：必须展开 anchor / alias

`_deep_merge_dicts` 只复制引用，所以合并后的 dict 里常见同一个 list / dict 被多处指向。
`yaml.safe_dump` 遇到这种结构会写成 `&id001` / `*id001` 锚点与别名，而 `rcl` **拒绝**
这类文件（`Will not support aliasing`），且没有放宽的选项。

因此临时 merged YAML 一律经 `dump_ros2_params_yaml()` 写出：其中的 `Ros2ParamSafeDumper`
把 `ignore_aliases()` 置为 `True`，强制每个值完整展开。
`write_temp_ros2_control_yaml`（merged 配置）与 `write_spawner_controller_param_file`
（spawner 参数文件）都走这条路径；后者用延迟 import，避免把 `robot_utils` 的
`xacro` / `ament_index` 依赖带进 `controller_utils`。

### `hardware` 取值与仿真时钟

`hardware:=` → xacro `ros2_control_hardware_type`，由 [`simulation_hardware.xacro`](xacro/ros2_control/simulation_hardware.xacro) 的 `simulation_hardware_plugin` 选插件。`use_sim_time` 由 `hardware_uses_sim_time` / `resolve_use_sim_time` 推导（显式 `true`/`false` 优先；空则按表）。

| `hardware` | 插件 | `use_sim_time` | 说明 |
|------------|------|----------------|------|
| `mock_components` | `GenericSystem` | false | 无仿真 |
| `gz` | `GazeboSimSystem` | true | Gazebo |
| `isaac` | `TopicBasedSystem` | true | 话题桥 `/isaac/joint_*` |
| `isaac_sim` | `IsaacSimSystem` | true | 进程内 CM；需 `isaac_prim_path`（ArtRoot） |
| `motrix_sim` | `MotrixSystem` | true | MotrixSim 进程内 CM（`motrix_ros2_control`） |
| `real` | 各机真机块 | false | 不走 simulation macro |

`isaac_sim` 时把 ArtRoot 经 `launch_configurations["isaac_prim_path"]`（或 emit `--isaac-prim-path`）传入 `build_xacro_mappings`，写入 `<param name="prim_path">`。无 prim 时 URDF 仍可生成，但 CM 无法绑定 articulation。

部分机型 xacro 有 `validated_hardware_type` 白名单；新增 backend 须写入该列表，否则 xacro 会故意失败。

### `{hardware}.yaml` 典型用途（Isaac 话题桥）

部分机器人在 Isaac 中不宜 claim velocity/effort（TopicBasedSystem 对 MIX 支持差）。可在该机器人包放置：

```text
<robot>_description/config/ros2_control/isaac.yaml
```

在 `hardware:=isaac` 时自动合并，例如把 `command_interfaces` / `state_interfaces` 收成仅 `position`。  
**URDF 导出的 IF 须与 claim 一致**（由该机器人自己的 `xacro/ros2_control/*.xacro` 按 `ros2_control_hardware_type` 分支处理）。

| 目标 | 做法 |
|------|------|
| Isaac 用 position-only | 提供 `isaac.yaml` 改 claim + xacro 在 isaac 下只导出 position（例：`arx_lift2s`） |
| Isaac 仍用 MIX / 原配置 | **不要**放会覆盖 IF 的 `isaac.yaml`；URDF 继续导出完整 IF |
| 进程内 IsaacSimSystem | `hardware:=isaac_sim` + `isaac_prim_path`；YAML overlay 文件名仍可为 `isaac.yaml`（emit 用 `hardware_yaml=isaac`）或另放 `isaac_sim.yaml` |
| 其它硬件特化 | 同理可放 `gz.yaml` / `real.yaml` 等，文件名 = launch `hardware` 值 |

Variant 与 hardware 可同时生效（先 variant，后 hardware）；hardware 侧通常只改接口能力，不替代机型变体字段。

示例（Lift2S 话题桥）：

```bash
ros2 launch ocs2_arm_controller full_body.launch.py \
  robot:=arx_lift2s hardware:=isaac
# → 合并 arx_lift2s_description/config/ros2_control/isaac.yaml
```

## Launch 一等参数

由 `create_common_launch_arguments` / `create_robot_profile_launch_arguments` 等声明（具体 launch 可只挂子集）。

| 参数 | 含义 |
|------|------|
| `robot_profile` | profile YAML 绝对/相对路径 |
| `use_profile_eef` | 是否应用 `defaults.end_effectors`（默认 `true`） |
| `type` | 对称末端，或臂拓扑 `left`/`right`/`dual`（拓扑不会展开成 `left_type`/`right_type`） |
| `left_type` / `right_type` | 左右末端键 |
| `ft` / `left_ft` / `right_ft` | 力传感器（覆盖 profile `hardware.left_ft/right_ft`） |
| `tcp_offset_xyz` / `tcp_offset_rpy` | 对称 TCP 偏移 |
| `left_tcp_offset_*` / `right_tcp_offset_*` | 分侧 TCP 偏移 |
| `chassis` / `arms` / `variant` / `chassis_joints_movable` | 平台 xacro，见下节；`variant` 同时可触发 `{variant}.yaml` 控制器 overlay |
| `hardware` | 仿真/真机插件（→ `ros2_control_hardware_type` / `{hardware}.yaml`）；见上表，含 `isaac_sim` |
| `use_sim_time` | 空则按 `hardware` 推导（`gz`/`isaac`/`isaac_sim` → true） |
| `isaac_prim_path` | 仅 `isaac_sim`：ArtRoot prim，写入 IsaacSimSystem `prim_path` |
| `collider` / `skin` / `direction` | 常用模型 xacro |

`resolve_robot_type`：**CLI `type` > 该机 `xacro/robot.xacro` 的 default**。profile eef 走 `resolve_control_sides`（受 `use_profile_eef` 约束）。`type` 与左右侧皆空时，仅 `load_robot_config` 做 EEF compose，并把结果放进 `RobotConfigMeta.resolved_type`；OCS2 context 从 meta 回填 `configs`，不再二次解析 type。

### 平台槽位：`chassis` / `arms` / `variant`

由 `create_platform_launch_arguments()` 声明，供人形 / 移动底盘 xacro 使用（独立机械臂 launch 不挂这组）。`humanoid.launch.py`、`component.launch.py` 以及 OCS2 `full_body` / `split_body` / `demo` 已接入。

解析顺序（`resolve_robot_arms` / `resolve_robot_variant`）：**CLI > profile `platform.*` > 该机 `xacro/robot.xacro` 的 default**。空字符串表示不向 xacro 传该参数。

| 参数 | 作用 | 典型键 |
|------|------|--------|
| `chassis` | 底盘型号 | 机型相关 |
| `arms` | 可换双臂套件 | 仅换臂人形需要（如 W1 / W2R）。键名应对应 `{key}_description`，或带 `_v<digits>` 代际后缀（落到去掉后缀的包）。臂写死的机型（如 W2 = M6-CCS）不必声明 |
| `variant` | 机型变体（外观、立柱等） | 机型相关；不要把机械臂套件或代际写进 `platform.variant` |
| `chassis_joints_movable` | 底盘关节是否可动 | `true` / `false` |

`arms` **不会**触发 `config/ros2_control/{arms}.yaml` overlay（那是 `variant` 的职责）。只有会换臂的人形才需要 `arms`：整机与对应独立臂描述应声明同一个参数，保证可视化 URDF 与 OCS2 planning URDF 用同一套件。臂固定的机型保持不声明即可。公共层不再把 `arms` 隐式改写成 `variant`（`variant` 留给外观 / OEM）。`planning_robot_for_arm_family` 用 ament 查找 `{key}_description`；找不到时去掉末尾 `_v<digits>` 再试。

```bash
ros2 launch robot_common_launch humanoid.launch.py robot:=fiveages_w1 arms:=ar5_ccs
ros2 launch robot_common_launch humanoid.launch.py robot:=fiveages_w2r arms:=ar5_srs
```

### 前缀逃逸口

| 前缀 | 用途 |
|------|------|
| `xacro_*` | 任意 xacro arg |
| `hardware_*` | 真机参数（仅 real 路径注入） |

一等参数优先于同名的 `xacro_left_ft` / `xacro_left_tcp_offset_*` 等。

### 通用示例

```bash
# 任意 profile 路径
ros2 launch <pkg> <file>.launch.py \
  robot:=<robot_name> \
  robot_profile:=/path/to/machine_profile.yaml

# CLI 覆盖 FT / TCP（表达式）
ros2 launch robot_common_launch humanoid.launch.py robot:=<robot_name> \
  robot_profile:=/path/to/machine_profile.yaml \
  ft:=kwr75_485 \
  tcp_offset_rpy:="0 0 ${PI/2}"

# 不用 profile 末端，改用 CLI；platform / ft / tcp_offset 仍可来自 profile
ros2 launch <pkg> <file>.launch.py \
  robot_profile:=/path/to/machine_profile.yaml \
  use_profile_eef:=false \
  left_type:=rg75 right_type:=linkerhand_o7

# CLI 覆盖双臂套件（platform.arms）
ros2 launch robot_common_launch humanoid.launch.py robot:=<robot_name> \
  robot_profile:=/path/to/machine_profile.yaml \
  arms:=ar5_srs
```

## Launch 入口（节选）

```bash
colcon build --packages-up-to robot_common_launch --symlink-install
source install/setup.bash
```

| 场景 | Launch |
|------|--------|
| 通用可视化 | `visualize.launch.py` / `humanoid.launch.py` / `manipulator.launch.py` |
| 夹爪 / 灵巧手 | `gripper.launch.py` / `hand.launch.py` |
| 部件 | `component.launch.py` |
| 控制器管理 | `controller_manager.launch.py` |
| 导航 | `navigation*.launch.py` |

机器人专用用法与本机 profile 文件约定，见各 `*_description` 包文档。

## 相关代码

- [`robot_common_launch/common/launch_arg_utils.py`](robot_common_launch/common/launch_arg_utils.py) — profile、CLI、mappings（含 `create_platform_launch_arguments` / `resolve_robot_arms` / `planning_robot_for_arm_family`）
- [`robot_common_launch/common/launch_utils.py`](robot_common_launch/common/launch_utils.py) — 可视化 mappings / 通用 DeclareLaunchArgument
- [`robot_common_launch/common/robot_utils.py`](robot_common_launch/common/robot_utils.py) — `load_robot_config`（含 variant / hardware overlay）、planning URDF
- [`robot_common_launch/common/controller_manager_setup.py`](robot_common_launch/common/controller_manager_setup.py) — 向 `load_robot_config` 传入 `hardware`
