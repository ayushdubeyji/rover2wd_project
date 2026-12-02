#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="usb"
ENV_NAME="lolin32_lite"
TARGET_ARG=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --usb)
      MODE="usb"
      if [[ $# -gt 1 && ! "$2" =~ ^-- ]]; then
        TARGET_ARG="$2"
        shift
      fi
      shift
      ;;
    --ota)
      MODE="ota"
      if [[ $# -gt 1 && ! "$2" =~ ^-- ]]; then
        TARGET_ARG="$2"
        shift
      fi
      shift
      ;;
    --test-bench)
      ENV_NAME="lolin32_lite_bench"
      shift
      ;;
    *)
      echo "Usage: $0 [--usb [PORT]] [--ota [HOST]] [--test-bench]"
      exit 1
      ;;
  esac
done

PIO_BIN="${PIO_BIN:-pio}"
if ! command -v "$PIO_BIN" >/dev/null 2>&1; then
  if [[ -x "/c/Espressif/tools/python/Scripts/pio.exe" ]]; then
    PIO_BIN="/c/Espressif/tools/python/Scripts/pio.exe"
  fi
fi

echo "================================================================"
echo " SAFETY REMINDER: Switch the 2S Li-ion battery OFF before"
echo " connecting a USB cable to the WEMOS LOLIN32 Lite!"
echo "================================================================"

if [[ "$MODE" == "usb" ]]; then
  if [[ -n "$TARGET_ARG" ]]; then
    "$PIO_BIN" run -d "$SCRIPT_DIR" -e "$ENV_NAME" -t upload --upload-port "$TARGET_ARG"
  else
    "$PIO_BIN" run -d "$SCRIPT_DIR" -e "$ENV_NAME" -t upload
  fi
else
  OTA_HOST="${TARGET_ARG:-rover2wd.local}"
  "$PIO_BIN" run -d "$SCRIPT_DIR" -e "$ENV_NAME"
  BIN_PATH="$SCRIPT_DIR/.pio/build/$ENV_NAME/firmware.bin"
  echo "Uploading $BIN_PATH to http://$OTA_HOST/update ..."
  curl --fail -F "update=@${BIN_PATH}" "http://${OTA_HOST}/update"
  echo ""
fi
