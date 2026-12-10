#!/bin/bash

echo "Setting up Bluetooth for BLE HID..."

# Bring up Bluetooth
sudo hciconfig hci0 up
sudo hciconfig hci0 name "BBB-Keyboard"

# Configure with bluetoothctl
sudo bluetoothctl <<EOF
power on
discoverable on
pairable on
agent NoInputNoOutput
default-agent
EOF

echo ""
echo "Bluetooth configured. Device name: BBB-Keyboard"
echo "Ready to run the Python launcher script."
