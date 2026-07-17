# GF3 USB Wired Control GUI

## Overview
This GUI replaces XBee wireless control with USB serial control.
It sends differential-axis commands for shoulder (M2/M3) and elbow (M4/M5), plus single-axis commands for M1 and M6.

## Features
- Shoulder control (M1 + M2/M3 differential X/Y axis)
- Elbow control (M4/M5 differential X/Y axis)
- Wrist control (M6)
- Position and velocity sliders for each joint group
- Axis-level engage toggles (M1, Shoulder X/Y, Elbow X/Y, M6)
- Master engage toggle (all axes on/off)
- Real-time plots with different colors per motor:
  - Position
  - Temperature (motor + FET)
  - Torque
- Detailed motor debug panel with mode and fault code per motor
- Threshold-based warning colors for temperature and torque
- Fault code reference table (codes currently observed in stream)
- Fault code mapping expanded to moteus documented ranges (including limit codes 96-105)

## Firmware USB Commands
- `USBCTRL <m1_pos_rev> <m1_vel> <sh_x_rev> <sh_y_rev> <sh_vel> <el_x_rev> <el_y_rev> <el_vel> <m6_pos_rev> <m6_vel>`
- `USBSTREAM <0|1>`
- `USBENABLE`
- `USBDISABLE`
- `USBSTOP`
- `USBPING`
- `USBHELP`
- `USBENGAGE <mask 0..63>` (bit0..5 = M1,M2,M3,M4,M5,M6)
- `USBENGAGEALL <0|1>`

## Telemetry Line Format
Firmware streams one line every 100 ms:

`USBSTAT key=value key=value ...`

Includes:
- control active flag
- shoulder/elbow axis current and target values
- per-motor position, velocity, motor temperature, FET temperature, torque, mode, fault

Warning thresholds used by GUI:
- Temperature warning: >=60 C
- Temperature critical: >=70 C
- Torque warning: abs(torque) >=4.0
- Torque critical: abs(torque) >=8.0

## Install (PC)
Use your Python environment and install:

- `pyserial`
- `matplotlib`

Example:

```bash
pip install pyserial matplotlib
```

## Run
From project root:

```bash
python3 Host/usb_control_gui.py
```

Automatic logging run (recommended for debugging):

```bash
Host/run_gui_with_auto_log.sh
```

This creates per-run logs in `Host/logs/gui_session_YYYYMMDD_HHMMSS.log`.

Then:
1. Select serial port (for example `/dev/ttyACM0`)
2. Click Connect
3. Adjust sliders
4. Monitor graphs and fault panel

## Notes
- Position sliders are in degrees in GUI, converted to revolutions before sending.
- Elbow Axis2 range is 0 to 100 deg.
- This GUI expects firmware with XBee parser disabled in main loop and USB command support enabled.

## Log Analysis
Analyze the latest GUI session log:

```bash
python3 Host/analyze_gui_session_log.py
```

Analyze a specific log file:

```bash
python3 Host/analyze_gui_session_log.py --log Host/logs/gui_session_YYYYMMDD_HHMMSS.log
```
