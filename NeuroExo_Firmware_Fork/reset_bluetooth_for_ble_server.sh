#!/bin/bash
# Complete Bluetooth Reset for BLE Data Server
# Reverts all changes and prepares for normal BLE operation

echo "=========================================="
echo "🔄 Complete Bluetooth Reset"
echo "=========================================="
echo ""

# 1. Kill ALL Bluetooth and Python processes
echo "Step 1: Stopping all processes..."
sudo pkill -9 python3
sudo pkill -9 python
sudo pkill -9 bluetoothd
sudo systemctl stop bluetooth
sleep 2

# 2. Verify everything is dead
if pgrep bluetoothd > /dev/null || pgrep python3 > /dev/null; then
    echo "⚠️  Some processes still running, forcing kill..."
    sudo pkill -9 bluetoothd
    sudo pkill -9 python3
    sleep 1
fi
echo "✅ All processes stopped"

# 3. Remove ALL Bluetooth data and configurations
echo ""
echo "Step 2: Clearing all Bluetooth data..."
sudo rm -rf /var/lib/bluetooth/*
sudo rm -f /etc/bluetooth/main.conf
sudo rm -f /etc/systemd/system/bluetooth.service
echo "✅ Bluetooth data cleared"

# 4. Reload systemd to default
echo ""
echo "Step 3: Reloading systemd..."
sudo systemctl daemon-reload
echo "✅ systemd reloaded"

# 5. Unload and reload Bluetooth kernel modules
echo ""
echo "Step 4: Resetting Bluetooth hardware..."
sudo rmmod bnep 2>/dev/null
sudo rmmod rfcomm 2>/dev/null
sudo rmmod hci_uart 2>/dev/null
sudo rmmod bluetooth 2>/dev/null
sleep 2

sudo modprobe bluetooth
sudo modprobe hci_uart
sudo modprobe rfcomm
sudo modprobe bnep
sleep 2
echo "✅ Bluetooth modules reloaded"

# 6. Reset the adapter
echo ""
echo "Step 5: Configuring adapter..."
sudo hciconfig hci0 down
sleep 1
sudo hciconfig hci0 up
sudo hciconfig hci0 reset
sudo hciconfig hci0 piscan
sudo hciconfig hci0 sspmode 0  # Disable SSP for simpler pairing
echo "✅ Adapter configured"

# 7. Start the system bluetooth service
echo ""
echo "Step 6: Starting Bluetooth system service..."
sudo systemctl start bluetooth
sleep 3

# 8. Verify service is running
if systemctl is-active --quiet bluetooth; then
    echo "✅ Bluetooth service is running"
else
    echo "⚠️  Bluetooth service failed to start"
    echo "    Trying manual start..."
    sudo /usr/lib/bluetooth/bluetoothd &
    sleep 3
fi

# 9. Final status check
echo ""
echo "=========================================="
echo "📊 Final Status"
echo "=========================================="
echo ""

echo "Bluetooth service:"
systemctl status bluetooth --no-pager -l | head -5
echo ""

echo "Adapter state:"
hciconfig hci0
echo ""

echo "bluetoothd processes running:"
ps aux | grep bluetoothd | grep -v grep
echo ""

echo "=========================================="
echo "✅ Bluetooth Reset Complete!"
echo "=========================================="
echo ""
echo "Your system is now ready for:"
echo "  sudo python3 ble_server.py"
echo ""
echo "To connect from your app:"
echo "  - Device should advertise as 'beagleboneBLE'"
echo "  - Service UUID: 12345678-1234-1234-1234-123456789abc"
echo ""
