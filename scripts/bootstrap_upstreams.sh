#!/usr/bin/env bash
# Shallow-clone verified upstream UE5 plugins into Plugins/ (not committed to git).
# Usage:
#   bash scripts/bootstrap_upstreams.sh [--rcl-ue] [--colosseum] [--cesium] [--dry-run]
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PLUGINS_DIR="${REPO_ROOT}/Plugins"
mkdir -p "${PLUGINS_DIR}"

INCLUDE_RCLUE=1
INCLUDE_COLOSSEUM=0
INCLUDE_CESIUM=0
DRY_RUN=0

for arg in "$@"; do
  case "$arg" in
    --rcl-ue) INCLUDE_RCLUE=1 ;;
    --no-rcl-ue) INCLUDE_RCLUE=0 ;;
    --colosseum) INCLUDE_COLOSSEUM=1 ;;
    --cesium) INCLUDE_CESIUM=1 ;;
    --dry-run) DRY_RUN=1 ;;
    *)
      echo "Unknown option: $arg" >&2
      echo "Usage: $0 [--rcl-ue|--no-rcl-ue] [--colosseum] [--cesium] [--dry-run]" >&2
      exit 2
      ;;
  esac
done

clone_upstream() {
  local name="$1"
  local url="$2"
  local target="$3"
  local note="$4"
  echo "==> [${name}] ${url}"
  echo "    Target: ${target}"
  echo "    Note:   ${note}"
  if [[ -e "${target}" ]]; then
    echo "    [skip] Already exists."
    return 0
  fi
  if [[ "${DRY_RUN}" -eq 1 ]]; then
    echo "    [dry-run] git clone --depth 1 --recurse-submodules --shallow-submodules ${url} ${target}"
    return 0
  fi
  git clone --depth 1 --recurse-submodules --shallow-submodules "${url}" "${target}"
  local sha
  sha="$(git -C "${target}" rev-parse HEAD)"
  echo "    [ok] Cloned HEAD=${sha} (pin this SHA in your release branch!)"
}

if [[ "${INCLUDE_RCLUE}" -eq 1 ]]; then
  clone_upstream \
    "rclUE" \
    "https://github.com/rapyuta-robotics/rclUE.git" \
    "${PLUGINS_DIR}/rclUE" \
    "Checkout tag/branch matching your UE5.4/5.5 + ROS 2 Jazzy/Humble distro; then enable rclUE in PatrolTwinUE5.uproject."
fi

if [[ "${INCLUDE_COLOSSEUM}" -eq 1 ]]; then
  clone_upstream \
    "Colosseum" \
    "https://github.com/codexlabsllc/Colosseum.git" \
    "${PLUGINS_DIR}/Colosseum" \
    "Run Colosseum build.sh, link Unreal/Plugins/AirSim into Plugins/AirSim, and enable AirSim in PatrolTwinUE5.uproject."
fi

if [[ "${INCLUDE_CESIUM}" -eq 1 ]]; then
  clone_upstream \
    "cesium-unreal" \
    "https://github.com/CesiumGS/cesium-unreal.git" \
    "${PLUGINS_DIR}/CesiumForUnreal" \
    "Prefer official prebuilt Cesium for Unreal release for UE5.4/5.5, or build cesium-native via CMake."
fi

echo "Done. See HANDOFF.md for UE5 project generation and build commands."
