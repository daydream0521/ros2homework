# 医院语义感知配送与巡检系统

完整系统在 M1 医院世界、实测栅格地图和 Nav2 参数上增加了人员、椅子、视觉与任务逻辑。工程保留 `hospital_bringup`、`hospital_mission`，新增 `hospital_vision`。主入口为 `full_system.launch.py`，单独验证导航时仍可运行 M1 的 `navigation.launch.py`。

## 环境与启动

先按根目录 README 配置 Ubuntu 22.04、ROS2 Humble、Gazebo Classic 11、TurtleBot3、Nav2 和 SLAM Toolbox。视觉还需要系统 Python 的 OpenCV、NumPy 和 pip。

```bash
sudo apt install python3-opencv python3-numpy python3-pip
cd ~/hospital_robot_ws
bash scripts/setup_vision.sh
bash scripts/ros-env colcon build --base-paths src --symlink-install
export ROS_DOMAIN_ID=117
bash scripts/ros-env ros2 launch hospital_bringup full_system.launch.py
```

图形终端中启动可同时显示 Gazebo 和 RViz。可用 `gui:=false rviz:=false` 关闭两个客户端并保留当前图形会话供 Gazebo 摄像头渲染。用 `model:=/绝对路径/model.onnx` 更换相同输出格式的 YOLOX ONNX 模型，用 `vision_config:=/绝对路径/config.yaml` 调整阈值和频率。用 `vision:=false person:=false` 调试纯导航。默认会加载场景人员和椅子，人员不会自行走开。动态避让演示使用 `person:=false`，由验收脚本在导航中调用 Gazebo 服务放入人员，并在暂停后移除。

在另一个终端设置同一 ROS 域，先订阅状态：

```bash
bash scripts/ros-env ros2 topic echo /mission/status
```

再次开启同域终端，等 Nav2 lifecycle 管理器报告 active 后启动任务。逐条执行，每项等待终态。

```bash
# 单目标接口沿用 M1
bash scripts/ros-env ros2 topic pub --once /mission/target std_msgs/msg/String "{data: nurse_station}"
bash scripts/ros-env ros2 topic pub --once /mission/task std_msgs/msg/String "{data: 'deliver ward_b'}"
bash scripts/ros-env ros2 topic pub --once /mission/task std_msgs/msg/String "{data: 'deliver ward_a'}"
bash scripts/ros-env ros2 topic pub --once /mission/task std_msgs/msg/String "{data: patrol}"
bash scripts/ros-env ros2 topic pub --once /mission/control std_msgs/msg/String "{data: cancel}"
```

`/vision/image` 可添加到 RViz 的 Image 显示。带类别、置信度、像素框、相机帧和时间的 JSON 字符串发布在 `/vision/detections`。区域观测在 `/semantic/observations`，巡检结束的汇总在 `/semantic/patrol_report`，当前目标区域在 `/mission/area`。报告和目标区域使用 transient local，可通过 `ros2 topic echo --qos-durability transient_local` 读取最近发布值。

## 实现与答辩要点

- **相机到语义。** Waffle Pi 的真实 RGB 帧送入 YOLOX Nano。带框图保留 ROS 图像时间戳。语义节点把 AMCL 给出的机器人地图位置划入房间矩形区域，并记录类别、置信度、时间和当前任务阶段。巡检每个区域、每个类别保存一次最高置信度观测。观测区域是机器人所在的位置，输出没有目标地图坐标。
- **语义到运动。** YOLOX 的人员框结合相机内参转换为 LiDAR 前向角区，在时间匹配的扫描中取稳健近距样本。该值是角区扫描距离，场景有遮挡时仍可能包含其他障碍。通过 `/speed_limit` 下发限速，近距离由任务节点取消当前 Action，取消完成后进入等待里程计确认停稳后发布暂停。清空需要连续观测和对应角区 LiDAR 通行条件。恢复重发当前阶段，Nav2 控制器始终负责速度指令。
- **任务与结果。** YAML 配置四个地点及巡检路线。配送按物资区、目标病房、护士站依次执行。在病房到达时记录模拟交付。收到 Nav2 失败结果则停止后续阶段，人工取消也经同一个 Action 客户端执行。单目标仍使用原状态语义，多点任务附带阶段和区域。
- **验收演示。** 先展示相机框和降速，接着展示 `PAUSING`、`PAUSED`、`RESUMING` 和真实到达，再展示配送阶段、巡检结果与失败分支。人员模型移除由 Gazebo 服务完成，检测和状态来自真实节点。

```bash
# 完整系统演示使用实测配置。用独立的测试 ROS 域。
bash scripts/ros-env ros2 launch hospital_bringup full_system.launch.py person:=false camera_rate:=8 vision_config:="$PWD/evidence/full/demo-vision.yaml"
# 另一个同域终端等 Nav2 active 后执行
bash scripts/ros-env python3 scripts/check_full.py nurse_station --single \
  --deploy-person src/hospital_bringup/worlds/person.sdf --release-person --release-delay 0.8 \
  --output evidence/full/screenshots --record runtime/traffic-demo.avi
bash scripts/ros-env python3 scripts/check_full.py "deliver ward_b" \
  --output evidence/full/screenshots --record runtime/delivery.avi
bash scripts/ros-env python3 scripts/check_full.py patrol \
  --output evidence/full/screenshots --record runtime/patrol.avi
```

实测日志和图像见 [验收记录](../evidence/full/验收记录.md)。录制合成文件为 [演示视频](../evidence/full/hospital-full-demo.mp4)。

## 依赖与授权

- [Megvii YOLOX 官方 ONNX Runtime 示例及 Nano 权重](https://github.com/Megvii-BaseDetection/YOLOX/tree/main/demo/ONNXRuntime)，模型与实现基于 Apache-2.0 项目。安装脚本从官方版本下载 COCO 权重，仓库中不分发权重文件。
- [ONNX Runtime](https://github.com/microsoft/onnxruntime) 使用 MIT 许可证。本次使用 1.18.1 CPU 轮子，下载到工作区 `runtime/ort`。
- 人员外观使用 Gazebo Classic 11 随系统安装的 `stand.dae`，依赖其发行包和随附授权，不复制网格到仓库。人员碰撞模型与椅子几何体由本工程定义。
- FFmpeg 用于剪辑真实相机录像。实测环境从 imageio-ffmpeg 0.6.0 获得 FFmpeg 7.0.2 静态二进制，其构建启用了 GPL v3。仓库只保存产出的视频和剪辑脚本。
