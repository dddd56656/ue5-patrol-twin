# UE5 ↔ ROS 2 ↔ OriginBot RDK X5 全链路说明

本文件描述同一套 ROS 2 契约如何在 **UE5 仿真（`PatrolTwinUE5`）**、**Gazebo Harmonic（`patrol-bot-ros2`）**、**无 GPU 伴随仿真（`companion_sim/`）** 与 **OriginBot RDK X5 真车** 之间平滑切换。

---

## 一、分层数据流

```mermaid
flowchart LR
    subgraph Sim["UE5 5.4/5.5 + PatrolTwinBridge"]
        COORD["CoordinateBridge\n(cm LH Z-up <-> m RH Z-up)"]
        TWIN["UPatrolRobotTwinComponent\n(/odom, /cmd_vel, /robot_status, Geo-Fence)"]
        LIDAR["UPatrolLiDARComponent\n(LineTraceSingleByChannel -> LaserScan/PC2)"]
        DEF["ABridgeDefectOverlayActor\n(civil-twin-inspector 3D Markers)"]
        COL["Colosseum (可选 SITL/HITL)"]
        CES["Cesium for Unreal (可选 3D Tiles)"]
    end

    subgraph Bus["ROS 2 DDS 总线 (Config/ros2_topics.yaml)"]
        RCL["rclUE / JSON Bridge"]
    end

    subgraph Stack["上层感知与任务栈 (patrol-bot-ros2)"]
        NAV["SLAM Toolbox / Cartographer\nNav2 (base_footprint, Twist)"]
        VIS["OpenCV HSV/QR 视觉检测"]
        CTI["civil-twin-inspector 病害/工单"]
    end

    subgraph HW["实物执行端 (Ubuntu 22.04 + ROS 2 Humble)"]
        OB["OriginBot RDK X5\n(rmw_cyclonedds_cpp, ttyS1)"]
    end

    COORD --> TWIN
    LIDAR --> RCL
    TWIN --> RCL
    DEF <-- "/civil_twin/defects_json" --- CTI
    COL -.可选.-> RCL
    CES -.地理锚点.-> DEF
    RCL <--> NAV
    RCL --> VIS
    NAV <-- "仅切换 bringup Profile" --> OB
```

---

## 二、已知 Jazzy / Humble 兼容陷阱与固化修复

所有修复均固化于 [Config/ros2_topics.yaml](../Config/ros2_topics.yaml)：

1. **`/clock` 重复与大小写错误**：固定唯一一条 `/clock`，类型严格使用大写 `rosgraph_msgs/msg/Clock`（避免小写 `clock` 在 Jazzy 桥接失效）。
2. **`/imu` 缺失导致建图转弯重影**：显式桥接 `/imu`（`sensor_msgs/msg/Imu`，`imu_link`，50 Hz，`sensor_data` QoS）。
3. **TF 参考系不一致**：`odom -> base_footprint -> base_link -> {laser_link, imu_link, camera_link -> camera_optical_frame}` 全栈统一 `base_footprint`，禁止混用 `base_link` 与 `base_footprint`。
4. **`Twist` vs `TwistStamped`**：Nav2 在 Jazzy 引入 `enable_stamped_cmd_vel`。本项目与 `patrol-bot-ros2` 默认锁定 `enable_stamped_cmd_vel: false`，统一使用非 stamped `geometry_msgs/msg/Twist`。
5. **底盘尺寸真源**：`wheel_separation = 0.1078 m`、`wheel_radius = 0.03425 m`、`robot_radius = 0.14 m`、`base_footprint -> base_link z = 0.05325 m`。
6. **中间件与录制格式**：
   - 仿真（Ubuntu 24.04 + **ROS 2 Jazzy**）：`use_sim_time: true`、`rmw_fastrtps_cpp`、`rosbag2` 存储 `mcap`。
   - 真车（OriginBot RDK X5 + Ubuntu 22.04 + **ROS 2 Humble**）：`use_sim_time: false`、`rmw_cyclonedds_cpp`（需与 PC 同 `ROS_DOMAIN_ID` 并绑定真实网卡）、`rosbag2` 存储 `sqlite3`。

---

## 三、坐标系差异备忘（极易踩坑）

| 系统 | 惯例 | 单位 | 典型变换（相对于 ROS REP-103） |
| :--- | :--- | :--- | :--- |
| ROS 2 (`map`/`odom`/`base_footprint`) | 右手系，Z 向上，`+X` 前、`+Y` 左 | 米 (m) / 弧度 (rad) | 基准 |
| UE5 (`PatrolTwinBridge`) | 左手系，Z 向上，`+X` 前、`+Y` 右 | 厘米 (cm) / 角度 (deg) | 位置 `(100x, -100y, 100z)`；`FRotator(-pitch_deg, -yaw_deg, +roll_deg)`；`FQuat(-qx, +qy, -qz, +qw)` |
| AirSim / Colosseum (`colosseum_settings.json`) | 机体局部 FRD / 世界 NED（`+Z` 向下） | 米 (m) / 角度 (deg) | 机体对齐局部坐标 `(x, -y, -z)`；若对接真实正北 NED 世界坐标还需做 ENU→NED 90° 偏航交换 `(north=y_enu, east=x_enu, down=-z_enu)` |

---

## 四、Colosseum 与 Cesium 可选集成要点

### 4.1 Colosseum（`Config/colosseum_settings.json`）
- 将 `Config/colosseum_settings.json` 复制到 `~/Documents/AirSim/settings.json`（Windows: `%USERPROFILE%\Documents\AirSim\settings.json`）。
- 端口 `ApiServerPort: 41451` 仅绑定 `127.0.0.1`；传感器外参与 `sensors.xacro` 对齐（`Lidar1` 16 线 10 Hz，`front_camera` 640×480 FOV 80°）。

### 4.2 Cesium for Unreal（`georeference_origin`）
- 启用 `CesiumForUnreal` 后，在场景放置 `CesiumGeoreference` 并填入 `data/scene_layout.json` 的教学示范锚点：
  - `latitude_deg`: `30.506`
  - `longitude_deg`: `114.342`
  - `height_m`: `32.0`
- 若内网离线或无 Cesium Ion token，仅使用本地 `scripts/ue_editor_build_scene.py` 生成的 `BasicShapes` 场景即可完整跑通巡检与病害叠加。

---

## 五、迁移至 OriginBot RDK X5 实物Checklist

1. 将上层任务/导航节点保持不变，仅切换 `patrol_bringup` Profile 为 `real_originbot_x5.yaml`（`ros_distro: humble`、`use_sim_time: false`）。
2. 核对串口 `ttyS1`、速度标定系数（课程默认 `correct_factor_vx=0.898`、`correct_factor_vth=0.874`，建议按每台实车复测 1 m 直线 + 360° 原地旋转）。
3. 确认 `/hardware/set_actuator` 映射至 `originbot_buzzer` / `originbot_led` 服务，`/robot_status` 汇聚 `originbot_status` 电池电压与急停状态。
4. 先在抬起车轮或开阔场地验证 `0.5 s` `/cmd_vel` 看门狗刹车与 `0.22 m` 障碍急停，再进入实景巡检。
