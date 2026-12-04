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
- 启用自动门后可用 `/mission/task` 的 `door_cross` 任务验证西向东穿越。机器人到达西侧等待点后请求开启，门控确认实际扫描连续通畅后继续。Gazebo 模型位姿只用于门的物理防夹判断和独立实验记录。若门故障，跨区任务使用当前位置重新规划主走廊。专用穿门任务或缺少替代路线时返回设施失败。
- 装卸由配送到站及确认事件触发。未交付物资随车返航，已装载任务会延迟紧急抢占直到安全卸载。取消并保留物资时，操作者可在任务结束后发送 `unload` 给 `/mission/control` 确认已取回物资。
- route_selection 控制多路线规划，traffic_memory 控制记忆代价。完整候选路线通过 Nav2 `ComputePathThroughPoses` 计算。结果发布于 `/traffic/decision`，短期记录发布于 `/traffic/memory`。记忆随时间衰减，重新观察到通道净空时更新。
- 巡检事件发布于 `/patrol/anomaly`，下一次实际相机帧保存在 anomaly_capture 指定的位置。复检等待有限，证据不足时输出待确认状态。程序不会把检测到普通家具直接作为通行异常。

场景模型为项目内自制 SDF 基础几何体。外观调研参考 [AWS 医院世界](https://github.com/aws-robotics/aws-robomaker-hospital-world)，门的设施请求与状态分离参考 [Open-RMF](https://github.com/open-rmf)，未引入其运行依赖。

## 对照复现

[18 组对照数据和汇总](../evidence/v3/phase-c/benchmark/对照结果.md)。

先在有 Git 仓库的主机执行 `git archive --format=tar --output=v2-mission.tar 91dff9b src/hospital_mission`。将归档复制到 Ubuntu 的 `/dev/shm/v2-mission.tar`，在 Ubuntu 工作区执行以下命令。

```bash
cd ~/hospital_robot_ws
study=/dev/shm/v3-study
baseline="$study/baseline"
mkdir -p "$baseline" "$study/ros" "$study/tmp"
export TMPDIR="$study/tmp"
tar -xf /dev/shm/v2-mission.tar -C "$baseline"
bash scripts/ros-env colcon --log-base "$baseline/log" build \
  --base-paths "$baseline/src" --build-base "$baseline/build" \
  --install-base "$baseline/install" --packages-select hospital_mission
prefix="$baseline/install/hospital_mission"
cp src/hospital_mission/config/locations_v3.yaml "$prefix/share/hospital_mission/config/"
ROS_LOG_DIR="$study/ros" V2_MISSION_PREFIX="$prefix" ROS_DOMAIN_ID=70 \
  bash scripts/traffic_v3_experiments.sh "$study/runs" 3
python3 scripts/summarize_v2.py "$study"/runs/*/
```

V2 组使用 `91dff9b` 的任务节点，V3 两组使用同一节点并只切换记忆代价。三个组使用同一 V3 场景、地图、行人配置和目的地点。每种策略运行持续拥堵和第一趟后移除障碍两种条件，各重复三次。每次从相同出生点出发，连跑东端、西端、东端。到达后才发送下一目标。移除障碍组等待 6 仿真秒，让行人移动和传感器重新观测。

任务、轨迹和路线决策均保存为日志。物理间距按实时中心距减去 0.23 m 机器人等效半径和 0.22 m 行人碰撞柱半径估算。重复接近次数以中心距进入 1.2 m、越过 1.3 m 后允许再次计数。耗时以仿真时钟计，未收齐终态的试验保留输入与已完成阶段。


## 防夹专项

先在 Ubuntu 启动独立仿真，再在另一个终端使用相同 ROS 域运行试验脚本。试验使用真实行人模型，读取 Gazebo 实际门板高度及门控状态。

```bash
export ROS_DOMAIN_ID=65
bash scripts/ros-env ros2 launch hospital_bringup hospital_v3.launch.py \
  gui:=false rviz:=false console:=false vision:=false door:=true \
  "pedestrian_config:=$PWD/scripts/door_interlock_fixture.yaml"
```

```bash
export ROS_DOMAIN_ID=65
bash scripts/ros-env python3 -u scripts/check_v3_interlock.py
```


## Humble TF 更新停滞

若当前安装为 tf2_ros 0.25.23，且日志出现导航层的 TF 时间一直停在同一时刻，可在试验终端加载 Humble 0.25.24 的配套库。上游该版本修复了 TF 请求与回调之间的锁反转。保持原有 apt 系统安装。以下版本来自本轮 Ubuntu 使用的 ROS2 镜像。

```bash
tfdir=/dev/shm/hospital-tf2-0.25.24
mkdir -p "$tfdir/download" "$tfdir/prefix"
(
  cd "$tfdir/download" || exit
  apt-get download ros-humble-tf2=0.25.24-1jammy.20261105.205742 \
                   ros-humble-tf2-ros=0.25.24-1jammy.20261110.101213
  for deb in ./*.deb; do dpkg-deb -x "$deb" "$tfdir/prefix"; done
)
export HOSPITAL_TF2_LIB="$tfdir/prefix/opt/ros/humble/lib"
bash scripts/ros-env ldd /opt/ros/humble/lib/nav2_controller/controller_server | grep tf2
```

在设置环境变量的终端按前述方式启动系统或实际对照试验。调用工作区的 scripts/ros-env 时才加载该路径，虚拟机重启后需要重新解包临时目录。[0.25.24 官方变更](https://github.com/ros2/geometry2/blob/0.25.24/tf2_ros/CHANGELOG.rst) · [上游故障记录](https://github.com/ros2/geometry2/issues/992)
