#!/bin/bash
# Final startup script for BLE HID Keyboard
# This ensures only YOUR service is running, not the system one

echo "=========================================="
echo "🎹 Starting BLE HID Keyboard"
echo "=========================================="

# 1. Kill everything Bluetooth
echo "Step 1: Stopping system Bluetooth services..."
sudo systemctl stop bluetooth 2>/dev/null
sudo killall -9 bluetoothd 2>/dev/null
sudo killall -9 python3 2>/dev/null
sleep 1

# 2. Reset adapter
echo "Step 2: Resetting Bluetooth adapter..."
sudo hciconfig hci0 down
sleep 1
sudo hciconfig hci0 up
sudo hciconfig hci0 piscan

# 3. Start bluetoothd manually (needed for D-Bus)
echo "Step 3: Starting bluetoothd..."
sudo /usr/lib/bluetooth/bluetoothd &
sleep 3

# 4. Wait for bluetoothd to register on D-Bus
echo "Step 4: Waiting for BlueZ D-Bus service..."
for i in {1..10}; do
    if dbus-send --system --print-reply --dest=org.bluez / org.freedesktop.DBus.Introspectable.Introspect >/dev/null 2>&1; then
        echo "✅ BlueZ D-Bus service ready"
        break
    fi
    echo "   Waiting... ($i/10)"
    sleep 1
done

# 5. Verify only one bluetoothd is running
BTCOUNT=$(ps aux | grep bluetoothd | grep -v grep | wc -l)
if [ $BTCOUNT -eq 1 ]; then
    echo "✅ Single bluetoothd instance running"
elif [ $BTCOUNT -gt 1 ]; then
    echo "⚠️  Multiple bluetoothd instances detected!"
    ps aux | grep bluetoothd | grep -v grep
else
    echo "❌ No bluetoothd running!"
    exit 1
fi

echo ""
echo "=========================================="
echo "✅ Ready to start Python script"
echo "=========================================="
echo ""
echo "Run: sudo python3 ble_hid_keyboard_working.py"
echo ""
echo "You should see only ONE 'beagleboneBLE' on your iPhone."
echo "If you see two, run this script again."
echo ""
