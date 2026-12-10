#!/usr/bin/env bash
# One-shot BlueZ baseline for iOS BLE HID

set -euo pipefail

if [[ ${EUID:-0} -ne 0 ]]; then
  echo "Run with sudo: sudo $0"
  exit 1
fi

need() { command -v "$1" >/dev/null 2>&1 || { echo "Missing '$1'. Install it and retry."; exit 1; }; }
need systemctl
need bluetoothctl

CONF="/etc/bluetooth/main.conf"
BT_NAME="Beagle-Keyboard"

echo "=========================================="
echo "🔧 BlueZ baseline for iOS BLE HID"
echo "Name: ${BT_NAME}"
echo "=========================================="
echo

echo "[1/3] Writing BlueZ config..."
cat > "$CONF" <<'EOF'
[General]
Name=Beagle-Keyboard
Class=0x000540
DiscoverableTimeout=0
PairableTimeout=0
EOF
chmod 0644 "$CONF"
echo "✅ Config written"
echo

echo "[2/3] Restarting bluetooth service..."
systemctl stop bluetooth.service
sleep 1
systemctl start bluetooth.service
sleep 2
echo "✅ Service restarted"
echo

echo "[3/3] Powering on adapter and setting discoverable..."
bluetoothctl <<'EOF'
power on
discoverable on
pairable on
quit
EOF
sleep 1

echo "✅ Adapter ready"
echo

echo "=========================================="
echo "✅ BlueZ setup complete!"
echo "=========================================="
echo "Adapter info:"
bluetoothctl show
echo
echo "Next: Run ble_hid_keyboard.py to advertise"
echo "=========================================="
