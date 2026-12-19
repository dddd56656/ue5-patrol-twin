# HANDOFF — `PatrolTwinUE5` 交接说明

## 1. 当前主机环境事实（请如实传达）

- **Unreal Engine 5 Editor 未安装在本机**（`C:\Program Files\Epic Games` 不存在），因此所有带 UE 反射宏（`UCLASS`、`USTRUCT`、`UFUNCTION`、`UPROPERTY`、`*.generated.h`）的插件 C++ 文件及 `*.Target.cs` / `*.Build.cs` **尚未经过 UHT/UBT 编译**。
- **已实际验证的内容**：
  - JSON/YAML 语法校验（Windows Python 3.11.5 + PyYAML）：`JSON_OK`（`PatrolTwinUE5.uproject`、`Plugins/PatrolTwinBridge/PatrolTwinBridge.uplugin`、`data/scene_layout.json`、`Config/colosseum_settings.json`），`YAML_OK`（`Config/ros2_topics.yaml`、`.github/workflows/ci.yml`），`ROS2_TOPICS_INVARIANTS_OK`（唯一大写 `/clock`、启用 `/imu`、统一 `base_footprint`）。
  - `scripts/ue_editor_build_scene.py`：`py_compile` 通过，辅助函数断言通过（`UE_PY_OK: boxes=10 cyls=8 wps=6 zones=4 defects=5`，`unreal` 模块延迟导入）。
  - `scripts/bootstrap_upstreams.ps1`：PowerShell AST 校验 `PS1_PARSE_ERRORS: 0`，`-IncludeColosseum -IncludeCesium -DryRun` 通过。
  - `scripts/bootstrap_upstreams.sh`：LF 行尾（`SH_CRLF: False`），Docker `ros:jazzy-ros-base` 中 `bash -n`（`SH_SYNTAX_OK`）与 `--colosseum --cesium --dry-run`（`SH_DRYRUN_OK`）通过。
  - `CoordinateBridge.h` / `CoordinateBridge.cpp`：通过 `-DPATROL_TWIN_STANDALONE_MATH=1` 在 Docker `ros:jazzy-ros-base`（`g++ 13.3.0 -std=c++20 -O1 -g -Wall -Wextra -Wpedantic -Wshadow -Werror -fsanitize=address,undefined`）中直接编译并跑通往返/旋转矩阵/四元数同态/角速度测试 → **`COORD_BRIDGE_OK cases=150`**（exit `0`）。
  - 零外部依赖伴随仿真器 `companion_sim/`（`patrol_twin_sim/{coords,world_twin,bridge,svg_viewer,__main__}.py`、`tests/test_twin_sim.py`、`demo_output/twin_preview.html`、`134,933` B）由兄弟任务 `ue5-companion` 交付并双环境验证（Windows Python 3.11.5 与 Docker `ros:jazzy-ros-base` Python 3.12.3 均为 `22/22` `unittest` OK，`demo` `overall_pass: true`），无需 GPU 或 UE5 Editor 即可运行。

## 2. 本次交付文件清单（引擎/插件侧）

- `PatrolTwinUE5.uproject`
- `Source/PatrolTwinUE5/`: `PatrolTwinUE5.Target.cs`, `PatrolTwinUE5Editor.Target.cs`, `PatrolTwinUE5.Build.cs`, `PatrolTwinUE5.h`, `PatrolTwinUE5.cpp`
- `Plugins/PatrolTwinBridge/`:
  - `PatrolTwinBridge.uplugin`
  - `Source/PatrolTwinBridge/PatrolTwinBridge.Build.cs`（自动探测可选 `rclUE` / `Colosseum` / `CesiumForUnreal`）
  - `Public/` & `Private/`: `PatrolTwinBridgeModule`, `CoordinateBridge`, `PatrolRobotTwinComponent`, `BridgeDefectOverlayActor`, `PatrolLiDARComponent`
- `Config/`: `DefaultEngine.ini`, `DefaultGame.ini`, `DefaultInput.ini`, `colosseum_settings.json`, `ros2_topics.yaml`
- `scripts/`: `bootstrap_upstreams.ps1`, `bootstrap_upstreams.sh`, `ue_editor_build_scene.py`
- `data/scene_layout.json`, `LICENSE`, `.gitignore`
- `README.md`, `docs/UPSTREAM_AND_PAPERS.md`, `docs/UE5_ROS2_HARDWARE_PIPELINE.md`, `HANDOFF.md`

> [!NOTE]
> `PatrolTwinUE5.Target.cs` 与 `PatrolTwinUE5Editor.Target.cs` 当前放在 `Source/PatrolTwinUE5/`。若在部分 UE5 IDE/UBT 模板中出现找不到 TargetRules 的提示，只需将这两个 `.Target.cs` 上移一层至 `Source/`（不要保留两份，否则重名编译报错）。

## 3. 在 GPU + UE 5.4/5.5 机器上的下一步精确命令

### Windows（PowerShell，假设 UE 5.4 安装在 `C:\Program Files\Epic Games\UE_5.4`）

```powershell
# 1. 可选：浅克隆上游开源插件（默认仅 rclUE）
powershell -ExecutionPolicy Bypass -File scripts/bootstrap_upstreams.ps1
# 完整版（含 Colosseum + Cesium）：
# powershell -ExecutionPolicy Bypass -File scripts/bootstrap_upstreams.ps1 -IncludeColosseum -IncludeCesium

# 2. 如有克隆对应插件，编辑 PatrolTwinUE5.uproject 将对应项改为 "Enabled": true
#    （Colosseum 需先按其文档编译，并将 Unreal/Plugins/AirSim 复制/链接至 Plugins/AirSim）

# 3. 生成工程文件
& "C:\Program Files\Epic Games\UE_5.4\Engine\Binaries\DotNET\UnrealBuildTool\UnrealBuildTool.exe" `
    -projectfiles -project="$PWD\PatrolTwinUE5.uproject" -game -rocket -progress

# 4. 编译 Editor 目标（首次自动编译 PatrolTwinBridge，根据 Plugins/ 自动设置 WITH_RCLUE/WITH_COLOSSEUM/WITH_CESIUM）
& "C:\Program Files\Epic Games\UE_5.4\Engine\Build\BatchFiles\Build.bat" `
    PatrolTwinUE5Editor Win64 Development -Project="$PWD\PatrolTwinUE5.uproject" -WaitMutex -FromMsBuild

# 5. 无头运行 UE5 Python 建景脚本生成 /Game/Maps/L_PatrolOfficeBridgeTwin
& "C:\Program Files\Epic Games\UE_5.4\Engine\Binaries\Win64\UnrealEditor-Cmd.exe" `
    "$PWD\PatrolTwinUE5.uproject" `
    -ExecutePythonScript="$PWD\scripts\ue_editor_build_scene.py" -unattended -nop4 -nosplash
```

### Linux（Ubuntu 22.04/24.04 + Vulkan GPU + UE 5.4/5.5 源码版）

```bash
bash scripts/bootstrap_upstreams.sh --rcl-ue
# 按需追加：--colosseum --cesium

"$UE5_ROOT/Engine/Build/BatchFiles/Linux/Build.sh" \
    PatrolTwinUE5Editor Linux Development -Project="$PWD/PatrolTwinUE5.uproject" -WaitMutex

"$UE5_ROOT/Engine/Binaries/Linux/UnrealEditor-Cmd" \
    "$PWD/PatrolTwinUE5.uproject" \
    -ExecutePythonScript="$PWD/scripts/ue_editor_build_scene.py" -unattended -nop4 -nosplash
```

## 4. 后续推荐开发项（供下一位 Agent/开发者）

1. 在已安装 `rclUE` 的 UE5 工程内，取消 `PatrolRobotTwinComponent.cpp` 中 `#if WITH_RCLUE` 分支下的注释，实际绑定 `UROS2NodeComponent` 的 `/cmd_vel` 订阅与 `/odom`、`/robot_status` 发布，并接入 `UPatrolLiDARComponent` 发布 `/scan` 与 `/lidar/points`。
2. 编写小型 ROS 2 转发节点订阅 `civil-twin-inspector` 的 `/civil_twin/defects_json` 并调用 `ABridgeDefectOverlayActor::LoadDefectsFromJson` / 刷新标记。
3. 使用 `scripts/ue_editor_build_scene.py` 扩展动态材质实例化（当前脚手架记录 RGBA 日志，C++ `ABridgeDefectOverlayActor` 已实现动态色标）。
4. 若启用 `Colosseum`，复制 `Config/colosseum_settings.json` 至用户 `Documents/AirSim/settings.json` 并验证 NED/FRD 与 REP-103 外参一致性。
5. 若本机或 CI 新增 UE5 镜像/编译机，请在 `git` 提交前将 `Binaries/`、`Intermediate/`、`Saved/`、`DerivedDataCache/` 维持在 `.gitignore` 中。
