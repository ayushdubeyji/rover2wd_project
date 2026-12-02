#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PORT="${ROVER2WD_PORT:-8080}"
ROVER_IP="${ROVER2WD_IP:-rover2wd.local}"
SIM_MODE="false"
OPEN_BROWSER="true"

for arg in "$@"; do
  case "$arg" in
    --sim) SIM_MODE="true" ;;
    --live) SIM_MODE="false" ;;
    --no-browser) OPEN_BROWSER="false" ;;
    --rover-ip=*) ROVER_IP="${arg#*=}" ;;
    --port=*) PORT="${arg#*=}" ;;
  esac
done

ROS_PID=""
SERVER_PID=""

cleanup() {
  trap - EXIT INT TERM
  if [[ -n "${SERVER_PID}" ]] && kill -0 "${SERVER_PID}" 2>/dev/null; then
    kill "${SERVER_PID}" 2>/dev/null || true
    wait "${SERVER_PID}" 2>/dev/null || true
  fi
  if [[ -n "${ROS_PID}" ]] && kill -0 "${ROS_PID}" 2>/dev/null; then
    kill -INT "${ROS_PID}" 2>/dev/null || true
    sleep 0.4
    kill -TERM "${ROS_PID}" 2>/dev/null || true
    wait "${ROS_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

set +u
for ros_setup in /opt/ros/*/setup.bash; do
  if [[ -f "${ros_setup}" ]]; then
    # shellcheck disable=SC1090
    source "${ros_setup}"
    break
  fi
done

if [[ -f "${PROJECT_DIR}/ros2_ws/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${PROJECT_DIR}/ros2_ws/install/setup.bash"
fi
set -u

if command -v ros2 >/dev/null 2>&1 && [[ -f "${PROJECT_DIR}/ros2_ws/install/setup.bash" ]]; then
  ros2 launch rover2wd_bringup rover_full.launch.py \
    sim:="${SIM_MODE}" \
    rover_ip:="${ROVER_IP}" &
  ROS_PID=$!
  python3 "${PROJECT_DIR}/dashboard/server.py" \
    --host 0.0.0.0 \
    --port "${PORT}" \
    --rover-ip "${ROVER_IP}" \
    --use-ros2 &
  SERVER_PID=$!
else
  SIM_FLAG=()
  if [[ "${SIM_MODE}" == "true" ]]; then
    SIM_FLAG=(--sim)
  fi
  python3 "${PROJECT_DIR}/dashboard/server.py" \
    --host 0.0.0.0 \
    --port "${PORT}" \
    --rover-ip "${ROVER_IP}" \
    --standalone \
    "${SIM_FLAG[@]}" &
  SERVER_PID=$!
fi

for _ in $(seq 1 60); do
  if python3 -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:${PORT}/api/health', timeout=0.5)" >/dev/null 2>&1; then
    break
  fi
  sleep 0.25
done

if [[ "${OPEN_BROWSER}" == "true" ]] && { [[ -n "${DISPLAY:-}" ]] || [[ -n "${WAYLAND_DISPLAY:-}" ]]; }; then
  if command -v xdg-open >/dev/null 2>&1; then
    xdg-open "http://localhost:${PORT}" >/dev/null 2>&1 &
  fi
fi

wait "${SERVER_PID}"
