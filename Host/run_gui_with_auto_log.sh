#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT_DIR"

if [[ -f ".venv/bin/activate" ]]; then
  # shellcheck source=/dev/null
  source .venv/bin/activate
fi

mkdir -p Host/logs

echo "Starting GUI with automatic session logging..."
python3 Host/usb_control_gui.py

echo "GUI closed. Latest log summary:"
python3 Host/analyze_gui_session_log.py
