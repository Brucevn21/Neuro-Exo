#!/bin/bash
# Fix BlueZ Security for iOS HID

echo "=========================================="
echo "🔒 Fixing BlueZ Security for iOS"
echo "=========================================="
echo ""

# 1. Kill ALL bluetooth processes
echo "Step 1: Killing all Bluetooth processes..."
sudo killall -9 bluetoothd 2>/dev/null
sudo killall -9 obexd 2>/dev/null
sudo systemctl stop bluetooth
sleep 2

# 2. Remove the problematic custom main.conf
echo "Step 2: Removing custom main.conf..."
sudo rm -f /etc/bluetooth/main.conf

# 3. Create proper main.conf with security enabled
echo "Step 3: Creating proper main.conf with LE Security..."
sudo tee /etc/bluetooth/main.conf > /dev/null << 'EOF'
[General]
# Device name
Name = beagleboneBLE

# Device class (0x000540 = Keyboard/Pointing device)
Class = 0x000540

# Always discoverable
DiscoverableTimeout = 0

# Enable LE Privacy
Privacy = device

# LE Security Mode (CRITICAL for iOS)
# This enables pairing/encryption
EnableLE = true
ControllerMode = dual

[LE]
# Enable LE features
MinConnectionInterval = 8
MaxConnectionInterval = 12

[GATT]
# Enable GATT caching
Cache = always
KeySize = 16
ExchangeMTU = 517
Channels = 1

[Policy]
# Auto-enable after pairing
AutoEnable = true
EOF

# 4. Clear ALL pairing cache
echo "Step 4: Clearing pairing cache..."
sudo rm -rf /var/lib/bluetooth/*/cache
sudo rm -rf /var/lib/bluetooth/*/[0-9A-F][0-9A-F]\:*

# 5. Reset Bluetooth hardware
echo "Step 5: Resetting Bluetooth hardware..."
sudo hciconfig hci0 down
sleep 1
sudo hciconfig hci0 up
sudo hciconfig hci0 reset

# 6. Enable LE Security Mode
echo "Step 6: Enabling LE Security and SSP..."
sudo hciconfig hci0 sspmode 1
sudo hciconfig hci0 piscan

# 7. Start bluetoothd properly with experimental features
echo "Step 7: Starting bluetoothd with proper flags..."
sudo /usr/lib/bluetooth/bluetoothd -E -d &
sleep 3

# 8. Configure adapter for LE
echo "Step 8: Configuring LE advertising..."
sudo hciconfig hci0 leadv 3
sudo hciconfig hci0 noscan

# 9. Verify
echo ""
echo "Step 9: Verification..."
echo "Bluetooth processes:"
ps aux | grep bluetoothd | grep -v grep
echo ""
echo "Adapter state:"
hciconfig hci0
echo ""

# Check for security errors
echo "Checking for recent security errors (should be none):"
dmesg | grep -i "security requested" | tail -5
if [ $? -eq 0 ]; then
    echo "⚠️  Still seeing security errors - may need kernel support"
else
    echo "✅ No security errors"
fi

echo ""
echo "=========================================="
echo "✅ Security Configuration Complete!"
echo "=========================================="
echo ""
echo "IMPORTANT: Check that bluetoothd is running with -E flag above"
echo ""
echo "Next steps:"
echo "1. On iPhone: Settings → Bluetooth → Forget 'beagleboneBLE'"
echo "2. Run: sudo python3 ble_hid_keyboard_fixed.py"
echo "3. On iPhone: Connect through Settings → Bluetooth"
echo "4. You should see a pairing dialog - tap 'Pair'"
echo "5. Open Notes and test keystroke"
echo ""
