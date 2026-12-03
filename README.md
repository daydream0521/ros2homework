# 医院语义感知配送与巡检机器人

完整系统的安装、任务接口、演示和授权说明见 [完整系统说明](docs/full-system.md)。下文保留 M1 的建图与导航使用方法。

# 医院仿真机器人基础导航 M1

本工程是《基于 ROS2 的医院场景语义感知自主配送与巡检机器人》的第一阶段。场景由中央走廊、护士站、物资区、病房 A 和病房 B 组成。走廊中间的橙色推车是静态避障测试对象。

## 工程结构

- `src/hospital_bringup/` 保存三份 Launch、Gazebo 世界、SLAM 与 Nav2 配置、RViz 配置及实测地图。
- `src/hospital_mission/` 保存 C++ 任务节点和地点 YAML。
- `scripts/` 保存环境入口、建图巡航脚本、实测辅助脚本和录像脚本。
- `evidence/` 保存真实运行日志、轨迹采样和截图。验收结论见 [验收记录](evidence/验收记录.md)。

基础模型和键盘控制来自 [ROBOTIS TurtleBot3 Humble 仿真](https://docs.robotis.com/docs/systems/turtlebot3/simulation/gazebo_simulation/)。定位、规划和控制采用 Nav2，建图采用 SLAM Toolbox。

## 环境与构建

使用 Ubuntu 22.04、ROS2 Humble、Gazebo Classic 11、RViz2 和 colcon。已有兼容依赖的虚拟机可直接编译。缺少依赖时，在 Ubuntu 安装：

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo \
  ros-humble-turtlebot3-teleop ros-humble-slam-toolbox ros-humble-navigation2 \
  ros-humble-nav2-bringup ros-humble-rviz2 ros-humble-robot-state-publisher
```

验收机已安装其余依赖，TurtleBot3 仿真和键盘包使用用户目录下的解包版本。需要同样复现时，在工程根目录运行：

```bash
mkdir -p upstream
(cd upstream && apt-get download ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-teleop && \
  for f in ros-humble-turtlebot3-*.deb; do dpkg-deb -x "$f" . || exit 1; done)
touch upstream/COLCON_IGNORE
```

编译和启动命令均在工程根目录执行。不同终端使用相同的 `ROS_DOMAIN_ID`，例如 109。

```bash
bash scripts/ros-env colcon build --base-paths src --symlink-install
export ROS_DOMAIN_ID=109
```

## 三种启动模式

三种入口分别包含所需组件。切换模式前用 Ctrl+C 停止当前 Launch。

```bash
# 纯仿真
bash scripts/ros-env ros2 launch hospital_bringup simulation.launch.py
# Gazebo 与实时建图
bash scripts/ros-env ros2 launch hospital_bringup mapping.launch.py
# Gazebo、已有地图、AMCL、Nav2 和任务节点
bash scripts/ros-env ros2 launch hospital_bringup navigation.launch.py
```

在 Ubuntu 桌面运行可同时看到 Gazebo 和 RViz2。自动测试可指定 `gui:=false rviz:=false`，纯仿真仅接受 `gui:=false`。导航模式使用仿真时间，AMCL 从默认生成位置 `(-4.5, 0, 0)` 初始化。需要校正时，在 RViz 用 **2D Pose Estimate** 指定真实位置和朝向。

## 建图与保存

启动建图后，在第二终端设置相同 ROS 域。运行键盘控制，按 `w/a/d/x` 调整运动、按空格停止。自动巡航脚本也可从默认起点探索全场，使用其中一种控制方式。

```bash
bash scripts/ros-env ros2 run turtlebot3_teleop teleop_keyboard
# 可选，完整实测地图采用该巡航路线
bash scripts/ros-env python3 scripts/explore.py
```

地图仍在发布时，从工程根目录保存并更新安装空间：

```bash
bash scripts/ros-env ros2 run nav2_map_server map_saver_cli \
  -f "$PWD/src/hospital_bringup/maps/hospital" \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=12.0
bash scripts/ros-env colcon build --base-paths src --symlink-install --packages-select hospital_bringup
```

工程内的 `hospital.yaml` 和 `hospital.pgm` 已保存实测地图。导航入口默认加载这份地图。可用 `map:=/绝对路径/地图.yaml` 指定其他地图，并同步调整 AMCL 初始位姿与目标坐标。

## 导航与任务演示

在 RViz 点击 **2D Goal Pose**，在自由区按住并拖动鼠标指定目标方向。首次演示可选择右上房间的护士站入口内侧，对应约 `(3.6, 2.45)`。

按地点名称导航时，先订阅状态，再发布目标。等待终态后发送下一目标。

```bash
bash scripts/ros-env ros2 topic echo /mission/status
# 第二终端
bash scripts/ros-env ros2 topic pub --once /mission/target std_msgs/msg/String "{data: nurse_station}"
```

| 地点 | 名称 | x / y / yaw |
| --- | --- | --- |
| 物资区 | `supply_area` | -3.6 / 2.45 / 1.57 |
| 护士站 | `nurse_station` | 3.6 / 2.45 / 1.57 |
| 病房 A | `ward_a` | -3.6 / -2.45 / -1.57 |
| 病房 B | `ward_b` | 3.6 / -2.45 / -1.57 |

地点来自 `hospital_mission/config/locations.yaml`，使用地图坐标。节点将任务转为 `NavigateToPose` Action，按 `状态 地点` 格式输出。目标已发送和已接受分别为 `SENT` 与 `ACTIVE`，成功、失败、中止取消按实际 Action 结果反馈。未知目标返回 `REJECTED_UNKNOWN`，当前任务执行中收到新任务返回 `REJECTED_BUSY`。

Nav2 使用半径 0.23 m、膨胀半径 0.48 m 和最高前进速度 0.26 m/s。视觉接口保留为 `/camera/image_raw` 与 `/camera/camera_info`。

## 55 秒演示录制

在 Ubuntu 图形桌面先打开导航、Gazebo 窗口和状态终端，等 Nav2 进入 active。安装 FFmpeg 后执行 `bash scripts/record_demo.sh`。录制使用 X11 桌面，55 秒自动结束。录制开始后立即发布 `nurse_station`，保留路径绕过橙色推车及状态变为 `SUCCEEDED` 的画面。发布前可用约 3 秒展示 Gazebo 全景，切到 RViz 后保持运行画面，再切到状态终端。若还需展示建图，可将实测建图窗口的短片段剪入，总时长控制在 60 秒以内。


## 动态医院 V2

V2 启动入口为 `dynamic_hospital.launch.py`。独立场景增加北侧连接通道和可连续移动的行人。任务节点支持受阻等待与绕行、紧急配送抢占、巡检断点恢复和交付确认。运行命令、接口和实验复现方法见 [V2 使用说明](docs/dynamic-hospital-v2.md)，实测结果见 [V2 验收记录](evidence/v2/验收记录.md)。

## 医院机器人 V3

V3 的入口、功能和验收状态见 [V3 使用说明](docs/hospital-v3.md) 与 [V3 验收记录](evidence/v3/验收记录.md)。
