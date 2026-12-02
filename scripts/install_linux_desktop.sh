#!/usr/bin/env bash
set -euo pipefail

TARGET_USER="${USER:-$(id -un)}"
USER_HOME="${HOME:-/home/${TARGET_USER}}"
PROJECT_DIR="${ROVER2WD_PROJECT_DIR:-${USER_HOME}/rover2wd_project}"
ICON_PATH="/home/${TARGET_USER}/rover2wd_project/dashboard/assets/rover_icon.png"
EXEC_PATH="/home/${TARGET_USER}/rover2wd_project/scripts/launch_rover_station.sh"

chmod +x "${PROJECT_DIR}/scripts/launch_rover_station.sh"
chmod +x "${PROJECT_DIR}/scripts/install_linux_desktop.sh"

mkdir -p "${USER_HOME}/Desktop"
mkdir -p "${USER_HOME}/.local/share/applications"

write_desktop_file() {
  local dest="$1"
  cat > "${dest}" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=Rover2WD Control
Comment=Launch Rover2WD ROS 2 & WebSocket Control Station
Exec=${EXEC_PATH}
Icon=${ICON_PATH}
Terminal=true
Categories=Development;Robotics;Science;
StartupNotify=true
EOF
  chmod +x "${dest}"
}

DESKTOP_SHORTCUT="${USER_HOME}/Desktop/Rover2WD-Control.desktop"
APP_SHORTCUT="${USER_HOME}/.local/share/applications/rover2wd-control.desktop"

write_desktop_file "${DESKTOP_SHORTCUT}"
write_desktop_file "${APP_SHORTCUT}"

if command -v gio >/dev/null 2>&1; then
  gio set "${DESKTOP_SHORTCUT}" metadata::trusted true 2>/dev/null || \
    dbus-launch gio set "${DESKTOP_SHORTCUT}" metadata::trusted true 2>/dev/null || true
fi

echo "Installed ${DESKTOP_SHORTCUT} and ${APP_SHORTCUT}"
