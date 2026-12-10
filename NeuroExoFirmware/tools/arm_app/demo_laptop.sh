#!/bin/sh
# Laptop demo of the full system while the BeagleBone can't hold the phone and Nano links at once:
#   laptop radio APP_ADAPTER  = the phone app   (browser app, phone_sim.py --web) -> BeagleBone
#   laptop radio NANO_ADAPTER = the BeagleBone's arm link (arm_app.py --bridge) -> Nano -> Teensy
#   The arm app window shows the arm live and has the "Intent to move" button (fake EEG intent).
# The BeagleBone reaches the laptop's bridge through an SSH tunnel over USB (its own bridge is stopped).
# Usage: ./demo_laptop.sh   (asks for the BeagleBone password for ssh, then for sudo)   Ctrl+C ends it.
# Radios: the TP-Link UB500 (USB id 2357:*) carries the Nano; the other radio carries the app. The board's
# old Bluetooth 4.1 chip drops links from some Bluetooth 5 dongles after 40 s, so keep the app on the built-in.
# hciN names swap between boots, so look them up by USB vendor (override with APP_ADAPTER / NANO_ADAPTER).
for h in /sys/class/bluetooth/hci?; do
  if [ "$(cat "$h/device/../idVendor" 2>/dev/null)" = 2357 ]; then dongle=$(basename "$h"); else builtin=$(basename "$h"); fi
done
APP_ADAPTER=${APP_ADAPTER:-$builtin}
NANO_ADAPTER=${NANO_ADAPTER:-$dongle}
[ -n "$APP_ADAPTER" ] && [ -n "$NANO_ADAPTER" ] || { echo "Need two Bluetooth radios (built-in + TP-Link dongle)"; exit 1; }
echo "App radio: $APP_ADAPTER   Nano radio: $NANO_ADAPTER"
BBB=${BBB:-debian@192.168.7.2}
cd "$(dirname "$0")" || exit 1

NEUROEXO_BT_ADAPTER=$NANO_ADAPTER .venv/bin/python -u arm_app.py --bridge 12000 &
BRIDGE=$!
.venv/bin/python -u phone_sim.py --web --adapter "$APP_ADAPTER" &
APP=$!
# SIGTERM lets both disconnect cleanly (a killed BLE client can leave the Nano not advertising).
trap 'kill -INT $APP; kill -TERM $BRIDGE; wait' INT TERM EXIT

# Tunnel the board's localhost:12000 to this laptop and stop the board's own bridge while it is up.
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=10 -R 127.0.0.1:12000:127.0.0.1:12000 "$BBB" \
  'sudo systemctl stop neuroexo-arm-bridge && echo "Tunnel up: the BeagleBone now uses the laptop for the arm. Ctrl+C to end." && sleep infinity'
# The board's bridge stays stopped afterwards; restart it there with: sudo systemctl start neuroexo-arm-bridge
