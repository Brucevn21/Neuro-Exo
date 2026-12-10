#!/bin/bash
# Complete BlueZ Reset Script - Restore to Clean Working State

echo "=========================================="
echo "🔧 Complete BlueZ Reset"
echo "=========================================="
echo ""

# 1. Stop all Bluetooth services
echo "Step 1: Stopping all Bluetooth services..."
sudo systemctl stop bluetooth
sudo killall bluetoothd 2>/dev/null
sudo killall obexd 2>/dev/null
sudo killall bluetooth-agent 2>/dev/null
sleep 1

# 2. Remove all custom configurations
echo "Step 2: Removing custom configurations..."
sudo rm -f /etc/systemd/system/bluetooth.service
sudo rm -f /etc/bluetooth/main.conf
sudo rm -f /var/lib/bluetooth/*/cache/*
sudo rm -rf /var/lib/bluetooth/*

# 3. Reset systemd to default
echo "Step 3: Resetting systemd to default..."
sudo systemctl daemon-reload

# 4. Completely reset Bluetooth hardware
echo "Step 4: Resetting Bluetooth hardware..."
sudo hciconfig hci0 down
sudo rmmod btusb 2>/dev/null
sudo rmmod bluetooth 2>/dev/null
sleep 1
sudo modprobe bluetooth
sudo modprobe btusb
sleep 2

# 5. Bring adapter back up
echo "Step 5: Bringing adapter back up..."
sudo hciconfig hci0 up
sudo hciconfig hci0 reset

# 6. Start bluetooth service with default settings
echo "Step 6: Starting Bluetooth service (default)..."
sudo systemctl start bluetooth
sleep 2

# 7. Configure adapter for BLE
echo "Step 7: Configuring adapter..."
sudo hciconfig hci0 down
sudo hciconfig hci0 up
sudo hciconfig hci0 piscan
sudo hciconfig hci0 sspmode 1
sudo hciconfig hci0 leadv 3

# 8. Verify adapter state
echo ""
echo "Step 8: Verifying adapter state..."
hciconfig hci0

# 9. Check for running processes
echo ""
echo "Step 9: Checking Bluetooth processes..."
ps aux | grep -E 'bluetoothd|obexd' | grep -v grep

echo ""
echo "=========================================="
echo "✅ BlueZ Reset Complete!"
echo "=========================================="
echo ""
echo "Current adapter status:"
hciconfig -a hci0
echo ""
echo "Next steps:"
echo "1. On iPhone: Settings → Bluetooth"
echo "2. Forget any 'beagleboneBLE' or 'BBB-Keyboard' devices"
echo "3. Run your original Python script:"
echo "   sudo python3 ble_hid_keyboard_fixed.py"
echo "4. Pair fresh from iPhone Settings → Bluetooth"
echo ""
