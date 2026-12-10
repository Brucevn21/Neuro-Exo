#!/bin/bash
# BlueZ Configuration Diagnostic Script

echo "=========================================="
echo "🔍 BlueZ Configuration Diagnostic"
echo "=========================================="
echo ""

echo "1. BlueZ Version:"
bluetoothctl --version
echo ""

echo "2. Bluetooth Service Status:"
sudo systemctl status bluetooth --no-pager -l
echo ""

echo "3. bluetoothd Process:"
ps aux | grep bluetoothd | grep -v grep
echo ""

echo "4. Checking for custom systemd override:"
if [ -f /etc/systemd/system/bluetooth.service ]; then
    echo "⚠️  FOUND custom bluetooth.service override!"
    cat /etc/systemd/system/bluetooth.service
else
    echo "✅ No custom systemd override (using default)"
    cat /lib/systemd/system/bluetooth.service 2>/dev/null | grep ExecStart
fi
echo ""

echo "5. Checking for custom main.conf:"
if [ -f /etc/bluetooth/main.conf ]; then
    echo "⚠️  FOUND custom main.conf!"
    cat /etc/bluetooth/main.conf
else
    echo "✅ No custom main.conf"
fi
echo ""

echo "6. Adapter State:"
hciconfig hci0
echo ""

echo "7. Adapter Details:"
sudo hciconfig hci0 -a
echo ""

echo "8. Paired Devices in Cache:"
sudo ls -la /var/lib/bluetooth/ 2>/dev/null
echo ""

echo "9. Current LE Advertising Status:"
sudo hcitool -i hci0 cmd 0x08 0x000a 2>/dev/null || echo "Not advertising"
echo ""

echo "10. Kernel Bluetooth Modules:"
lsmod | grep bluetooth
echo ""

echo "11. dmesg Bluetooth Errors (last 20):"
dmesg | grep -i bluetooth | tail -20
echo ""

echo "=========================================="
echo "Diagnostic Complete"
echo "=========================================="
