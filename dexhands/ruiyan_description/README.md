# 睿研 H2（RY-H2-W0611）

## 启动

在 `fa_w2_ws` 中执行。实机使用经典 CAN 1 Mbit/s。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
sudo ip link set can0 down
sudo ip link set can0 up type can bitrate 1000000
ros2 launch basic_joint_controller hand.launch.py \
  hand:=ruiyan type:=h2 hardware:=real_can direction:=1 \
  can_interface:=can0 use_rviz:=false
```

- 左手用 `direction:=1`，右手用 `direction:=-1`。
- 离线调试用 `hardware:=mock_components`，可跳过 CAN 配置。

## 查看状态

```bash
ros2 topic echo /joint_states
```

实机 `/joint_states` 显示 6 个主动关节和 5 个从动关节的位置与速度。从动关节由主动关节反馈按五次多项式计算，仅用于状态显示。

## 控制

启动后进入 HOLD。向 `/fsm_command` 发送 `std_msgs/msg/Int32` 切换模式。

| 值 | 操作 |
| ---: | --- |
| `1` | 进入 HOME |
| `101` / `102` | 在 HOME 中选择 `home_1` / `home_2` |
| `2` | 返回 HOLD |
| `4` | 从 HOLD 进入 MOVEJ |

进入 MOVEJ 后，按下表顺序发送六个关节目标，单位为 rad。以下目标与 [h2.yaml](config/ros2_control/h2.yaml) 中的 `home_2` 相同。

```bash
ros2 topic pub --once /fsm_command std_msgs/msg/Int32 '{data: 4}'
ros2 topic pub --once /hand_joint_controller/target_joint_position \
  std_msgs/msg/Float64MultiArray '{data: [1.39, 0.6, 0.5, 0.5, 0.5, 0.5]}'
```

| CAN ID | 轴 | ROS 关节名 | 角度范围 |
| ---: | --- | --- | --- |
| 1 | 拇指侧摆 | `thumb_joint1` | 0～121.9° |
| 2 | 拇指弯曲 | `thumb_joint2` | 0～100° |
| 3 | 食指 | `index_joint1` | 0～90° |
| 4 | 中指 | `middle_joint1` | 0～90° |
| 5 | 无名指 | `ring_joint1` | 0～90° |
| 6 | 小指 | `pinky_joint1` | 0～87.1° |

## 配置

HOME 姿态在 [h2.yaml](config/ros2_control/h2.yaml) 中设置。CAN 默认参数在 [side_systems.xacro](xacro/ros2_control/side_systems.xacro) 的 `ruiyan_can_system` 宏中设置，重新启动后生效。

| 参数 | 默认值 | 含义 |
| --- | ---: | --- |
| `rw_rate` | 50 | CAN 轮询频率，1～50 Hz |
| `initial_max_vel` | 0.9 | 乘以 2000 得到 CAN 速度字段，默认 1800 |
| `initial_max_torqe` | 0.5 | 乘以 1000 得到电流上限，默认 500 mA，`1.0` 对应 1000 mA |

接入机器人时，复用下列单侧宏。机器人 URDF 的关节名使用上表名称加上 `left_hand_` 或 `right_hand_` 前缀。

```xml
<xacro:include filename="$(find ruiyan_description)/xacro/ros2_control/side_systems.xacro"/>
<xacro:ruiyan_can_side_system side="left" can_interface="can0"/>
```
