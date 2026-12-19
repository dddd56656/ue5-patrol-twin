# 上游开源生态与架构参考依据

本文档仅引用本次任务中**已核验的真实开源仓库**，不编造任何未核验的论文 ID 或 DOI。

## 一、核心外部开源项目与分工

| 开源仓库 | 地址 | 在 `PatrolTwinUE5` 中的定位与复用策略 |
| :--- | :--- | :--- |
| `rapyuta-robotics/rclUE` | https://github.com/rapyuta-robotics/rclUE | **ROS 2 原生通信层**：在 UE 内直接封装 `rcl` 节点、Publisher/Subscriber/Service 与消息序列化，避免自研 DDS 协议栈。通过 `Plugins/PatrolTwinBridge/Source/PatrolTwinBridge/PatrolTwinBridge.Build.cs` 中的 `WITH_RCLUE` 宏按需启用。 |
| `codexlabsllc/Colosseum` | https://github.com/codexlabsllc/Colosseum | **多载具/飞控仿真扩展（AirSim UE5 分支）**：提供面向 UE5 的 Microsoft AirSim 社区继任实现，支持 PX4/ArduPilot SITL/HITL 与多传感器配置（本项目 `Config/colosseum_settings.json` 已预置 `Imu`、`Lidar1`、`front_camera` 模板）。 |
| `CesiumGS/cesium-unreal` | https://github.com/CesiumGS/cesium-unreal | **大尺度地理空间底座**：通过 3D Tiles 将桥梁、河道、走廊地形流式加载到 UE5 场景，锚定点在 `data/scene_layout.json` 的 `georeference_origin` 字段预留（武汉示范基地 `DEPOT-WH-00` 教学坐标）。 |
| `tier4/AWSIM` | https://github.com/tier4/AWSIM | **架构对比参考（Unity / Autoware 路线）**：参考其“仿真时间同步 + 传感器坐标系解耦 + 场景与感知逻辑分离”的工程边界，但本项目针对 UE5 渲染管线与 ROS 2 Nav2 巡检场景选型 `rclUE` + `Colosseum`。 |

## 二、为什么组合插件而非从零重写

1. **DDS 与 ROS 2 消息层**：直接复用 `rclUE`，保持与 ROS 2 Jazzy/Humble 生态（`nav_msgs`、`sensor_msgs`、`geometry_msgs`、`tf2_msgs`）的原生语义一致。
2. **飞控与高保真载具动力学**：无人机/巡检载具需要 SITL/HITL 时复用 `Colosseum`，而非在 `ActorComponent` 内手写刚体气动或飞控协议。
3. **全球 3D 地形与建筑群**：桥梁走廊场景可扩展 `cesium-unreal` 流式加载 3D Tiles，而 `PatrolTwinBridge` 仅聚焦薄胶水层（REP-103 坐标变换、地理围栏、病害叠加、确定性多通道射线雷达规格）。

## 三、自研联动仓库（只读对齐源）

| 仓库 | 对齐内容 |
| :--- | :--- |
| `dddd56656/patrol-bot-ros2` | `patrol_office.sdf`（10 m × 8 m 房间、墙体、圆柱障碍、红/绿/黄/蓝四色信标）、`patrol_route.yaml`（6 个巡检航点）、`ros_gz_bridge_patrol.yaml`（修复后的 `/clock` 大写类型与 `/imu` 桥接）、`nav2_jazzy.yaml`（统一 `base_footprint` 与 `enable_stamped_cmd_vel: false`）、`real_originbot_x5.yaml`（`wheel_separation=0.1078 m`、`robot_radius=0.14 m`、`originbot_status`/`originbot_buzzer`/`originbot_led`）、`sensors.xacro`（LiDAR/IMU/Camera 外参）、`RobotStatus.msg` 与 `SetActuator.srv` |
| `dddd56656/civil-twin-inspector` | `gis_assets.py`（ synthetic 武汉—岳阳示范走廊 `DEPOT-WH-00` / `BR-CB-05` / `BR-WH-01` / `TN-XN-04` / `BR-YY-09` 及 SCD2 状态机 `INTACT`/`HAIRLINE`/`MODERATE`/`CRITICAL`/`REPAIRED`）与 `crack_cv.py`（病害类型与 `EDUCATIONAL_MOCK_*` 教学演示声明） |

## 四、选型对比简表

| 维度 | `PatrolTwinUE5` (`rclUE` + `Colosseum` + `Cesium`) | `tier4/AWSIM`（参考） | `patrol-bot-ros2` Gazebo Harmonic |
| :--- | :--- | :--- | :--- |
| 引擎 | Unreal Engine 5.4 / 5.5 | Unity | Gazebo Harmonic (`gz-sim8`) |
| 主目标栈 | ROS 2 Jazzy/Humble + Nav2 + 桥梁巡检 | Autoware / ROS 2 | ROS 2 Jazzy + Nav2（物理基线） |
| 地理空间 3D Tiles | 支持（`cesium-unreal`） | 点云/矢量地图为主 | 轻量 SDF 世界 |
| 无 GPU 快速回归 | `companion_sim/` 零依赖 Python | 需 Unity / GPU | `mode:=mock` 纯 Python |
