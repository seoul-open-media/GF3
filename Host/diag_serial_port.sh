#!/usr/bin/env bash
set -u

PORT="${1:-/dev/ttyACM0}"
OUT="${2:-Host/logs/serial_diag_$(date +%Y%m%d_%H%M%S).log}"

mkdir -p "$(dirname "$OUT")"

run_section() {
  local title="$1"
  shift
  echo
  echo "===== ${title} ====="
  echo "$ $*"
  if "$@"; then
    return 0
  else
    local rc=$?
    echo "[WARN] command failed (exit=${rc})"
    return 0
  fi
}

{
  echo "Serial Port Diagnostic Report"
  echo "generated_at=$(date -Iseconds)"
  echo "host=$(hostname)"
  echo "user=$(whoami)"
  echo "pwd=$(pwd)"
  echo "port=${PORT}"

  run_section "System" uname -a
  run_section "Port Node" ls -l "${PORT}"
  run_section "TTY Devices" sh -c 'ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true'

  if command -v lsof >/dev/null 2>&1; then
    run_section "Open Handles (lsof)" lsof "${PORT}"
  else
    echo
    echo "===== Open Handles (lsof) ====="
    echo "lsof not installed"
  fi

  if command -v fuser >/dev/null 2>&1; then
    run_section "Open Handles (fuser)" fuser -v "${PORT}"
  else
    echo
    echo "===== Open Handles (fuser) ====="
    echo "fuser not installed"
  fi

  run_section "Potential Serial Users" sh -c "ps -ef | grep -E 'platformio|monitor|screen|minicom|picocom|python.*usb_control_gui|python3.*usb_control_gui|ttyACM0' | grep -v grep || true"

  run_section "Lock Files" sh -c 'ls -l /var/lock/LCK..* 2>/dev/null || true'

  if command -v systemctl >/dev/null 2>&1; then
    run_section "ModemManager Status" systemctl status ModemManager --no-pager
    run_section "brltty Status" systemctl status brltty --no-pager
  else
    echo
    echo "===== Service Status ====="
    echo "systemctl not available"
  fi

  if command -v dmesg >/dev/null 2>&1; then
    run_section "Kernel USB/ACM Events (tail 100)" sh -c "dmesg -T | grep -E 'ttyACM|cdc_acm|usb .*disconnect|usb .*reset|new full-speed USB device|new high-speed USB device' | tail -n 100"
  else
    echo
    echo "===== Kernel USB/ACM Events ====="
    echo "dmesg not available"
  fi

  run_section "Recent GUI Session Logs" sh -c 'ls -1t Host/logs/gui_session_*.log 2>/dev/null | head -n 5 || true'

  LATEST_GUI_LOG="$(ls -1t Host/logs/gui_session_*.log 2>/dev/null | head -n1 || true)"
  if [[ -n "${LATEST_GUI_LOG}" ]]; then
    echo
    echo "===== Latest GUI Log Tail (${LATEST_GUI_LOG}) ====="
    tail -n 60 "${LATEST_GUI_LOG}" || true
  fi
} >"${OUT}" 2>&1

echo "Diagnostic saved: ${OUT}"
