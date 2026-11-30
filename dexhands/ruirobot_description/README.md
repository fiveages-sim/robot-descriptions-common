# Ruirobot DexHands Description

本包包含睿研灵巧手的 Xacro 模型及网格资源。原始数据来自 `W0611LV.zip`（左手）和 `W0611RV.zip`（右手）；型号已确认为 H2，原始导出标识保留用于追溯。

## 1. Build

```bash
cd ~/ros2_ws
colcon build --packages-up-to ruirobot_description --symlink-install
```

## 2. Visualize the DexHands

复用 `robot_common_launch` 的可视化入口及公共 RViz 配置。

### Left Hand — H2（W0611LV）

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot_common_launch hand.launch.py hand:=ruirobot direction:=1
```

### Right Hand — H2（镜像待实现）

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot_common_launch hand.launch.py hand:=ruirobot direction:=-1
```

`direction` 默认值为 `1`，左右分支均调用 `Ruirobot_H2` 并传入该参数。网格统一位于 `meshes/H2/`。原始右手 Xacro 已删除；当前宏仅接收 `direction`，尚未使用它进行镜像，因此 `direction=-1` 暂时仍生成与左手相同的几何。


