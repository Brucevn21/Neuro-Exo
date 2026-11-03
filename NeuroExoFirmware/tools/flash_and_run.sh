#!/usr/bin/env bash
# Build and flash the Teensy and the Nano 33 BLE, then open the arm app and the
# joint visualizer. Bound to Ctrl+Shift+B (default build task in .vscode/tasks.json).
# Linux only: boards are found by their stable /dev/serial/by-id names.
set -euo pipefail

FIRMWARE_DIR="$(cd "$(dirname "$0")/.." && pwd)"
PIO="${PIO:-$HOME/.platformio/penv/bin/pio}"
TEENSY_GLOB='/dev/serial/by-id/usb-Teensyduino_*'
NANO_GLOB='/dev/serial/by-id/usb-Arduino_Nano_33_BLE_*'
LOG_DIR="$FIRMWARE_DIR/.pio/app_logs"

# The visualizer holds the Teensy port and the arm app may hold the BLE link;
# close old copies so the uploads and the fresh launches don't fight them.
pkill -f 'python.* joint_visualizer\.py' || true
pkill -f 'python.* arm_app\.py' || true

cd "$FIRMWARE_DIR"
"$PIO" run -e teensy41 -t upload
"$PIO" run -e nano33ble -t upload --upload-port "$NANO_GLOB"

# Wait for the Teensy to come back as a serial port after its reboot.
for _ in $(seq 1 50); do
    compgen -G "$TEENSY_GLOB" > /dev/null && break
    sleep 0.2
done
TEENSY_PORT="$(compgen -G "$TEENSY_GLOB" | head -n 1 || true)"
if [ -z "$TEENSY_PORT" ]; then
    echo "Teensy serial port not found after upload; not starting the apps." >&2
    exit 1
fi

# Detached (setsid) so they keep running after the VS Code task finishes.
mkdir -p "$LOG_DIR"
cd "$FIRMWARE_DIR/tools/arm_app"
setsid nohup .venv/bin/python arm_app.py > "$LOG_DIR/arm_app.log" 2>&1 < /dev/null &
cd "$FIRMWARE_DIR/tools/visualizer"
setsid nohup venv/bin/python joint_visualizer.py --port "$TEENSY_PORT" > "$LOG_DIR/visualizer.log" 2>&1 < /dev/null &

echo "Arm app and visualizer ($TEENSY_PORT) started; logs in $LOG_DIR"
