#!/bin/bash
# All-in-one BLE HID Keyboard startup

cd /home/debian/Brain-eNet_v4

echo "=========================================="
echo "🎹 BLE HID Keyboard - Complete Startup"
echo "=========================================="

# 1. Kill everything
echo "Step 1: Cleaning up..."
sudo systemctl stop bluetooth 2>/dev/null
sudo killall -9 bluetoothd 2>/dev/null
sudo killall -9 python3 2>/dev/null
sleep 2

# 2. Reset adapter
echo "Step 2: Resetting adapter..."
sudo hciconfig hci0 down
sleep 1
sudo hciconfig hci0 up
sudo hciconfig hci0 piscan

# 3. Start bluetoothd
echo "Step 3: Starting bluetoothd..."
sudo /usr/lib/bluetooth/bluetoothd &
sleep 3

# 4. Wait for D-Bus
echo "Step 4: Waiting for BlueZ D-Bus..."
for i in {1..10}; do
    if dbus-send --system --print-reply --dest=org.bluez / org.freedesktop.DBus.Introspectable.Introspect >/dev/null 2>&1; then
        echo "✅ BlueZ ready"
        break
    fi
    sleep 1
done

# 5. Verify
BTCOUNT=$(ps aux | grep bluetoothd | grep -v grep | wc -l)
if [ $BTCOUNT -ne 1 ]; then
    echo "❌ bluetoothd not running properly!"
    exit 1
fi

echo ""
echo "=========================================="
echo "🚀 Starting Python HID Keyboard Script"
echo "=========================================="
echo ""

# 6. Run Python script
sudo python3 ble_hid_keyboard_working.py
