#!/bin/sh
# Laptop demo of the full system while the BeagleBone can't hold the phone and Nano links at once:
#   laptop radio APP_ADAPTER  = the phone app   (browser app, phone_sim.py --web) -> BeagleBone
#   laptop radio NANO_ADAPTER = the BeagleBone's arm link (brain_bridge.py) -> Nano -> Teensy
# The BeagleBone reaches the laptop's bridge through an SSH tunnel over USB (its own bridge is stopped).
# Usage: ./demo_laptop.sh   (asks for the BeagleBone password for ssh, then for sudo)   Ctrl+C ends it.
# Radios: hciconfig -a. Default: built-in = hci0 for the app, USB dongle = hci1 for the Nano. The board's
# old Bluetooth 4.1 chip drops links from some Bluetooth 5 dongles after 40 s, so keep the app on the built-in.
APP_ADAPTER=${APP_ADAPTER:-hci0}
NANO_ADAPTER=${NANO_ADAPTER:-hci1}
BBB=${BBB:-debian@192.168.7.2}
cd "$(dirname "$0")" || exit 1

NEUROEXO_BT_ADAPTER=$NANO_ADAPTER .venv/bin/python -u brain_bridge.py --port 12000 &
BRIDGE=$!
.venv/bin/python -u phone_sim.py --web --adapter "$APP_ADAPTER" &
APP=$!
# SIGTERM lets both disconnect cleanly (a killed BLE client can leave the Nano not advertising).
trap 'kill -INT $APP; kill -TERM $BRIDGE; wait' INT TERM EXIT

# Tunnel the board's localhost:12000 to this laptop and stop the board's own bridge while it is up.
ssh -t -o ExitOnForwardFailure=yes -o ServerAliveInterval=10 -R 127.0.0.1:12000:127.0.0.1:12000 "$BBB" \
  'sudo systemctl stop neuroexo-arm-bridge && echo "Tunnel up: the BeagleBone now uses the laptop for the arm. Ctrl+C to end." && sleep infinity'
# The board's bridge stays stopped afterwards; restart it there with: sudo systemctl start neuroexo-arm-bridge
