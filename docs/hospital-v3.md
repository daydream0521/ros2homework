# 医院机器人 V3

V3 运行在 Ubuntu 22.04、ROS2 Humble 与 Gazebo Classic 11 上。环境和 YOLOX 权重沿用 [V2 使用说明](dynamic-hospital-v2.md)。Tk 控制台使用 Ubuntu 的 python3-tk、python3-pil.imagetk 和 NumPy。阶段实测见 [V3 验收记录](../evidence/v3/验收记录.md)。

```bash
cd ~/hospital_robot_ws
bash scripts/ros-env colcon build --symlink-install --packages-up-to hospital_bringup
export ROS_DOMAIN_ID=154
bash scripts/ros-env ros2 launch hospital_bringup hospital_v3.launch.py door:=true
```

在 Ubuntu 图形终端启动时，Gazebo、RViz2 与护士台默认打开。可以分别通过 gui、rviz、console 关闭。定位使用 V2 动态地图，地图中的门区保持可通行，实时门板由雷达和代价地图感知。V2 的 dynamic_hospital.launch.py 仍使用原世界文件。

## 操作

- 护士站可以下达普通和紧急配送、巡检、取消和确认交付。该界面直接发布已有 ROS2 指令。
- 独立的场景控制区可启动行人横穿、占道、迎面运动，设置门延迟或故障。机器人决策模块只读取实际传感器和导航状态。
- 启用自动门后可用 `/mission/task` 的 `door_cross` 任务验证西向东穿越。机器人到达西侧等待点后请求开启，门控确认实际扫描连续通畅后继续。Gazebo 模型位姿只用于门的物理防夹判断和独立实验记录。由于门体故障无法通行的任务返回设施失败。
- 装卸由配送到站及确认事件触发。未交付物资随车返航，已装载任务会延迟紧急抢占直到安全卸载。取消并保留物资时，操作者可在任务结束后发送 `unload` 给 `/mission/control` 确认已取回物资。
- route_selection 控制多路线规划，traffic_memory 控制记忆代价。完整候选路线通过 Nav2 `ComputePathThroughPoses` 计算。结果发布于 `/traffic/decision`，短期记录发布于 `/traffic/memory`。记忆随时间衰减，重新观察到通道净空时更新。
- 巡检事件发布于 `/patrol/anomaly`，下一次实际相机帧保存在 anomaly_capture 指定的位置。复检等待有限，证据不足时输出待确认状态。程序不会把检测到普通家具直接作为通行异常。

场景模型为项目内自制 SDF 基础几何体。外观调研参考 [AWS 医院世界](https://github.com/aws-robotics/aws-robomaker-hospital-world)，门的设施请求与状态分离参考 [Open-RMF](https://github.com/open-rmf)，未引入其运行依赖。

## 对照复现

```bash
bash scripts/traffic_v3_experiments.sh /tmp/v3-traffic-study 3
python3 scripts/summarize_v2.py /tmp/v3-traffic-study/*/
```

脚本在同一个 V3 世界和行人配置下，通过开关候选路线与记忆回放三组策略。每组跑持续拥堵、释放后恢复两种输入。固定端点 hall_east 与 hall_west 不会在阶段之间传送机器人，当前任务到达后才发布下一目标。释放条件预留 6 仿真秒供实体完成移动和实际传感器重新观测。最小表面间距用独立 Gazebo 观测的中心距减 0.23 m 机器人等效半径与 0.22 m 人物碰撞柱半径估算。脚本的每个试验目录保留任务、轨迹和决策，观察截止后仍未收到终态的任务单独记录。
