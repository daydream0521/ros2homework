# 动态医院 V2

V2 延续 Full System 的 TurtleBot3 Waffle Pi、AMCL、Nav2 和 YOLOX Nano。原版仍由 `full_system.launch.py` 启动。V2 使用独立的 `hospital_dynamic.world` 和 `hospital_dynamic.yaml`。病房、护士站、物资区沿用原位置，北侧隔墙增加连接口。新地图由 Gazebo 中的机器人采集 `/scan` 后交给 SLAM Toolbox 生成，采集时没有生成动态行人。

## 启动

在 Ubuntu 22.04、ROS2 Humble、Gazebo Classic 11 环境按 [Full System 依赖说明](full-system.md) 配置 TurtleBot3、Nav2、SLAM Toolbox 和 YOLOX Nano 权重。动态模型使用 Ubuntu Gazebo 安装自带的 `stand.dae`。模型控制依赖 `gazebo_ros_pkgs` 的状态插件和 `gazebo_msgs`，沿用仿真已有依赖，无需额外推理库。

```bash
cd ~/hospital_robot_ws
bash scripts/ros-env colcon build --symlink-install --packages-up-to hospital_bringup
export ROS_DOMAIN_ID=120
bash scripts/ros-env ros2 launch hospital_bringup dynamic_hospital.launch.py
```

在 Ubuntu 图形会话中启动可打开 Gazebo 和 RViz2。仅验证节点时可加 `gui:=false rviz:=false`；Gazebo 摄像头仍要在可渲染的图形环境中运行。可用 `pedestrian:=false` 复现调度和交付，`detour:=false` 复现等待后报告受阻，`mode:=baseline` 在相同地图和相机设置下运行 Full System 交通策略。V2 的相机默认 480×360、4 Hz，Gazebo 物理更新率 250 Hz，原版的默认相机和物理参数保持原值。

重建地图时先停止导航，启动建图，然后在另一终端执行探索和地图保存。在工程内更新地图前先核对地图坐标和地点配置。

```bash
bash scripts/ros-env ros2 launch hospital_bringup mapping.launch.py \
  world:="$PWD/src/hospital_bringup/worlds/hospital_dynamic.world"
bash scripts/ros-env python3 scripts/explore.py --north-link
bash scripts/ros-env ros2 run nav2_map_server map_saver_cli \
  -f src/hospital_bringup/maps/hospital_dynamic --ros-args -p map_subscribe_transient_local:=true
```

## 操作与状态

另开终端使用相同 `ROS_DOMAIN_ID` 查看状态。

```bash
bash scripts/ros-env ros2 topic echo /mission/status
bash scripts/ros-env ros2 topic echo /scenario/status
```

```bash
bash scripts/ros-env ros2 topic pub --once /mission/target std_msgs/msg/String '{data: ward_b}'
bash scripts/ros-env ros2 topic pub --once /mission/task std_msgs/msg/String '{data: patrol}'
bash scripts/ros-env ros2 topic pub --once /mission/task std_msgs/msg/String '{data: "deliver ward_a"}'
bash scripts/ros-env ros2 topic pub --once /mission/task std_msgs/msg/String '{data: "urgent ward_b"}'
bash scripts/ros-env ros2 topic pub --once /mission/control std_msgs/msg/String '{data: cancel}'
```

行人由 `/scenario/control` 接收 `start crossing`、`start blocking`、`pause`、`resume`、`reset` 和 `release`。用新仿真实例或者先重置后重跑场景。横穿从走廊一侧走到另一侧，持续占道在通道中间结束行程，`release` 让行人从当前位置继续走出通道。速度、开始延迟和路线在 `hospital_bringup/config/pedestrian.yaml` 中配置。可用以下命令启动占道。

```bash
bash scripts/ros-env ros2 topic pub --once /scenario/control std_msgs/msg/String '{data: "start blocking"}'
```

到达病房出现 `AWAITING_CONFIRMATION` 后，从状态中复制实际的 `ticket=` 值，再发送确认。无效或已超时的编号会被拒绝。默认等待 18 仿真秒，确认后发布 `DELIVERED` 并返航。超时发布 `HANDOFF_TIMEOUT`，仍尝试返回护士站，返航成功后以 `FAILED_HANDOFF_TIMEOUT` 结束。

```bash
read -r -p '输入本次交付编号: ' ticket
bash scripts/ros-env ros2 topic pub --once /mission/confirm std_msgs/msg/String "{data: '$ticket'}"
```

## 数据流与决策

- Gazebo 相机与 LiDAR 分别发布 `/camera/image_raw` 和 `/scan`。视觉节点将人物框的水平范围与实际扫描扇区关联，限速发布至 `/speed_limit`。部分遮挡时只在已有观测和新扫描支持下延续判断。停等后的放行需要多个连续图像周期及 LiDAR 前方净空。相机或雷达过期时进入 HOLD。
- Mission Manager 用 `NavigateToPose` 取消和恢复导航，收到取消结果后用三帧里程计判断停稳。持续 HOLD 时结合 Nav2 反馈位姿和当前规划，以及视觉关联的雷达观测，判断是否请求北侧绕行。首段用 Nav2 `ComputePathToPose` 检查绕行起步路径，后续依次访问两个北侧途经点，再返回原任务目标。没有已知可行替代路线时返回 `BLOCKED`。Nav2 始终持有底盘控制权。
- 紧急配送保存在一个待执行位置。人员安全暂停仍生效，等到可以切换且底盘停稳后保存原任务及阶段索引。紧急任务正常结束或导航失败后恢复未完成阶段。人工取消清除活动任务和被挂起任务。巡检语义报告不会把紧急配送期间的检测计入原巡检。
- Gazebo 模型位姿只出现在试验采集脚本 `scripts/observe_v2.py`，控制节点的输入为 ROS 传感器、导航和任务消息。

## 实验复现

```bash
ROS_DOMAIN_ID=121 bash scripts/v2_trial.sh /tmp/v2-block v2 ward_b --single --scenario blocking
ROS_DOMAIN_ID=122 bash scripts/v2_trial.sh /tmp/base-block baseline ward_b --single --scenario blocking
ROS_DOMAIN_ID=123 V2_PEDESTRIAN=false bash scripts/v2_trial.sh /tmp/v2-urgent v2 patrol --urgent ward_a --confirm --timeout 420
python3 scripts/summarize_v2.py /tmp/v2-block /tmp/base-block
```

试验脚本使用真实 ROS 输入发送任务、场景指令及模拟接收人员的确认，记录实际任务日志、轨迹、LiDAR 与代价地图读取结果。试验以 `events.jsonl` 的仿真时间计算耗时，障碍距离为 Gazebo 独立观测的机器人与人物碰撞柱中心距。实测判据与结果见 [V2 验收记录](../evidence/v2/验收记录.md)。

`scripts/run_v2_acceptance.sh` 在彼此独立的仿真实例中运行对照、调度异常、集成与原版回归试验。集成轮次用仿真输入在紧急配送阶段触发行人运动，并在同一次运行中测试抢占、交付确认和巡检恢复。用于验收的故障输入只在其单独配置文件中启用。
