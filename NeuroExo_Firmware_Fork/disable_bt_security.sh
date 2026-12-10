#!/bin/bash
# Disable all Bluetooth security - make it work like "before"

echo "=========================================="
echo "🔓 Disabling Bluetooth Security"
echo "=========================================="
echo ""

# Kill everything
sudo killall -9 bluetoothd 2>/dev/null
sudo killall -9 python3 2>/dev/null
sleep 1

# Clear cache
sudo rm -rf /var/lib/bluetooth/*

# Reset adapter
sudo hciconfig hci0 down
sleep 1
sudo hciconfig hci0 up

# CRITICAL: Disable all security features
echo "Disabling security features..."
sudo hciconfig hci0 noauth
sudo hciconfig hci0 noencrypt
sudo hciconfig hci0 noscan
sudo hciconfig hci0 piscan
sudo hciconfig hci0 sspmode 0  # Disable SSP

# Set to peripheral mode
sudo hciconfig hci0 class 0x000000  # No specific class

# Start bluetoothd with NO SECURITY
echo "Starting bluetoothd with security disabled..."
sudo /usr/lib/bluetooth/bluetoothd --nodetach --debug 2>&1 | grep -i "security\|pair" &
BTPID=$!
sleep 2

echo ""
echo "Bluetoothd PID: $BTPID"
echo ""
echo "Current adapter state:"
hciconfig hci0
echo ""
echo "=========================================="
echo "✅ Security disabled"
echo "=========================================="
echo ""
echo "Now:"
echo "1. On iPhone: Forget beagleboneBLE"
echo "2. Run: sudo python3 ble_hid_keyboard_working.py"
echo "3. Connect from iPhone"
echo "4. If it asks to pair, CANCEL/DISMISS the pairing dialog"
echo "5. It should connect without pairing"
echo "6. Test keystroke"
echo ""
echo "Press Ctrl+C to stop bluetoothd when done"
wait $BTPID
