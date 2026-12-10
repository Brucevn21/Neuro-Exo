#!/bin/bash

echo "===== Starting BLE Advertisement ====="

# Stop any existing advertising
sudo hciconfig hci0 down
sleep 1
sudo hciconfig hci0 up
sleep 1

# Set advertising parameters for BLE
# Advertising interval: min=160ms, max=160ms (0x00A0 = 160ms)
sudo hcitool -i hci0 cmd 0x08 0x0006 A0 00 A0 00 03 00 00 00 00 00 00 00 00 07 00

# Set advertising data
# This includes the device name and HID service UUID
# Format: Length, Type, Data
# 02 01 06 = Flags (General Discoverable, BR/EDR not supported)
# 03 03 12 18 = Complete list of 16-bit Service UUIDs (0x1812 = HID)
# 0C 09 42 42 42 2D 4B 65 79 62 6F 61 72 64 = Complete local name "BBB-Keyboard"
sudo hcitool -i hci0 cmd 0x08 0x0008 1E 02 01 06 03 03 12 18 0C 09 42 42 42 2D 4B 65 79 62 6F 61 72 64 00 00 00 00 00 00 00 00 00 00 00

# Enable advertising
sudo hcitool -i hci0 cmd 0x08 0x000a 01

echo ""
echo "BLE advertising started!"
echo "Device 'BBB-Keyboard' should now be visible on iOS"
echo ""