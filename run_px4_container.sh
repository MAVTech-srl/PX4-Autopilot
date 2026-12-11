#!/usr/bin/env bash
set -e

IMAGE_NAME="ghcr.io/mavtech-srl/px4-nuttx-simulation-jammy:dev"
CCACHE_DIR="${HOME}/.ccache"
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

mkdir -p "${CCACHE_DIR}"

docker pull "${IMAGE_NAME}"

if [ -n "${DISPLAY:-}" ]; then
  xhost +local:docker >/dev/null 2>&1 || true
fi

if [ "$#" -eq 0 ]; then
  set -- bash
fi

NVIDIA_MODE="${PX4_NVIDIA:-auto}"
case "${NVIDIA_MODE}" in
  auto)
    if command -v nvidia-smi >/dev/null 2>&1 &&
       nvidia-smi -L >/dev/null 2>&1 &&
       [ "$(docker info --format '{{with index .Runtimes "nvidia"}}yes{{end}}' 2>/dev/null)" = yes ]; then
      NVIDIA_MODE=on
    else
      NVIDIA_MODE=off
    fi
    ;;
  on|off) ;;
  *)
    echo "PX4_NVIDIA must be auto, on, or off." >&2
    exit 2
    ;;
esac

if [ "${NVIDIA_MODE}" = on ]; then
  GPU_ARGS=(
    --runtime=nvidia
    --gpus all
    --env=NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics,display,video
    --env=__NV_PRIME_RENDER_OFFLOAD=1
    --env=__GLX_VENDOR_LIBRARY_NAME=nvidia
  )
else
  echo "Starting PX4 with the standard Docker runtime (NVIDIA disabled)."
  GPU_ARGS=(--runtime=runc)
fi

docker run --init -it --rm --privileged \
  "${GPU_ARGS[@]}" \
  --env=LOCAL_USER_ID="$(id -u)" \
  --env=LOCAL_GROUP_ID="$(id -g)" \
  --env=GZ_PARTITION=sim \
  --env=CCACHE_DIR="${CCACHE_DIR}" \
  -v "${SCRIPT_DIR}:/PX4-Autopilot:rw" \
  -v /dev:/dev \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "${CCACHE_DIR}:${CCACHE_DIR}:rw" \
  -e DISPLAY="${DISPLAY}" \
  --network=host \
  -w /PX4-Autopilot \
  "${IMAGE_NAME}" \
  "$@"
