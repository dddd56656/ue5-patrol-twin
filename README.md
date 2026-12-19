# PatrolTwinUE5 — UE 5.4/5.5 机器人与土木基础设施数字孪生

> 将自研 ROS 2 巡检机器人项目（`dddd56656/patrol-bot-ros2`）与桥梁表观病害数字孪生项目（`dddd56656/civil-twin-inspector`）接入 **Unreal Engine 5.4/5.5**，通过组合真实开源生态插件（`rclUE`、`Colosseum`、`cesium-unreal`）实现 **物理渲染 + 坐标桥接 + 多线激光雷达仿真 + 地理围栏 + 桥梁病害 3D 标注**，避免重复造轮子。

> **教学演示声明**：`data/scene_layout.json` 与 `BridgeDefectOverlayActor` 中的全部桥梁坐标、病害尺寸及 `EDUCATIONAL_MOCK_*` 分级仅用于教学与软件联调演示，**绝非持证结构安全鉴定结论**。

---

## 目录结构

| 路径 | 职责 |
| :--- | :--- |
| `PatrolTwinUE5.uproject` | UE 5.4/5.5 工程清单（默认启用 `PatrolTwinBridge`、`PythonScriptPlugin`；可选 `rclUE`、`CesiumForUnreal`、`AirSim`） |
| `Source/PatrolTwinUE5/` | 主游戏模块与 Target/Build 规则文件（`PatrolTwinUE5.Target.cs`、`PatrolTwinUE5Editor.Target.cs`、`PatrolTwinUE5.Build.cs`） |
| `Plugins/PatrolTwinBridge/` | 核心桥接插件（自动探测 `Plugins/rclUE`、`Plugins/Colosseum`、`Plugins/CesiumForUnreal` 并注入 `WITH_RCLUE`/`WITH_COLOSSEUM`/`WITH_CESIUM`） |
| `Config/` | `DefaultEngine.ini`、`DefaultGame.ini`、`DefaultInput.ini`、`colosseum_settings.json`、`ros2_topics.yaml` |
| `data/scene_layout.json` | 统一场景真源（对齐 `patrol_office.sdf`、`patrol_route.yaml` 与 `civil-twin-inspector` 病害模型） |
| `scripts/bootstrap_upstreams.{ps1,sh}` | 浅克隆 `rclUE`、`Colosseum`、`cesium-unreal` 到 `Plugins/`（不提交大体积第三方仓库） |
| `scripts/ue_editor_build_scene.py` | UE5 Python Editor Scripting API 建景脚本（墙体、障碍、信标、桥墩、航点、地理围栏与病害标记） |
| `companion_sim/` | 零外部依赖 Python 3.11/3.12 伴随仿真器（无 UE5/GPU 时验证坐标换算、射线雷达、桥接与离线 SVG 预览） |
| `docs/` | 上游开源生态对比（`UPSTREAM_AND_PAPERS.md`）与 UE5 ↔ ROS 2 ↔ 真车链路（`UE5_ROS2_HARDWARE_PIPELINE.md`） |
| `HANDOFF.md` | 环境现状、已验证项、未执行项与 GPU/UE5 机器上手指令 |

---

## 快速开始

### 1. 无 GPU / 无 UE5 环境（立即验证伴随仿真与配置）

```powershell
# 运行零依赖 Python 伴随仿真器（由 companion_sim 提供）
$env:PYTHONPATH = "companion_sim"
python -m unittest discover -s companion_sim/tests -v
python -m patrol_twin_sim demo
```

查看 `companion_sim/demo_output/twin_preview.html`（零 CDN 离线自包含 HTML + 等轴测 SVG）。

### 2. 在配备 GPU + UE 5.4/5.5 的机器上构建完整工程

```powershell
# 1) 按需浅克隆上游开源插件（默认仅克隆 rclUE）
powershell -ExecutionPolicy Bypass -File scripts/bootstrap_upstreams.ps1
# 如需 Colosseum 与 Cesium:
# powershell -ExecutionPolicy Bypass -File scripts/bootstrap_upstreams.ps1 -IncludeColosseum -IncludeCesium

# 2) 按实际克隆结果在 PatrolTwinUE5.uproject 中将对应插件改为 "Enabled": true
# 3) 生成工程文件、编译 PatrolTwinUE5Editor 并运行自动化建景脚本（详细命令见 HANDOFF.md）
```

---

## 坐标系契约（已用 Docker `g++` 严格数学验证）

| 物理量 | ROS 2 REP-103（m, RH, Z-up） | UE5 世界坐标（cm, LH, Z-up） |
| :--- | :--- | :--- |
| 位置 / 线速度 | `(x, y, z)` | `(x * 100, -y * 100, z * 100)` |
| 方向单位向量 | `(dx, dy, dz)` | `(dx, -dy, dz)` |
| 欧拉角 | `(roll, pitch, yaw)` (rad, Z-Y-X) | `FRotator(Pitch=-pitch_deg, Yaw=-yaw_deg, Roll=+roll_deg)` |
| 四元数 | `(qx, qy, qz, qw)` | `(-qx, +qy, -qz, +qw)` |
| 角速度 | `(wx, wy, wz)` (rad/s) | `(-wx, +wy, -wz)` |

完整推导与 `PatrolTwinCoord` C++20 实现见 [CoordinateBridge.h](Plugins/PatrolTwinBridge/Source/PatrolTwinBridge/Public/CoordinateBridge.h)。

---

## 核心开源生态依赖（仅列出已核验仓库）

- [`rapyuta-robotics/rclUE`](https://github.com/rapyuta-robotics/rclUE) — UE5 原生 ROS 2 `rcl` 客户端
- [`codexlabsllc/Colosseum`](https://github.com/codexlabsllc/Colosseum) — Microsoft AirSim 的 UE5 社区维护分支
- [`CesiumGS/cesium-unreal`](https://github.com/CesiumGS/cesium-unreal) — 3D Tiles 地理空间地形与基础设施流式渲染
- [`tier4/AWSIM`](https://github.com/tier4/AWSIM) — Unity/Autoware 数字孪生架构对比参考
- 自研联动：`dddd56656/patrol-bot-ros2`、`dddd56656/civil-twin-inspector`

详情参见 [docs/UPSTREAM_AND_PAPERS.md](docs/UPSTREAM_AND_PAPERS.md)。

## 许可证

MIT License（见 [LICENSE](LICENSE)）。
