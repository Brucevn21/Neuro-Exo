#!/bin/bash
# Run this on the BeagleBone and paste the FULL output.
# Do NOT run the python keyboard script while running this.

echo "============================================"
echo "[1] BlueZ version"
echo "============================================"
bluetoothctl --version
dpkg -l | grep bluez

echo ""
echo "============================================"
echo "[2] All paired/known devices"
echo "============================================"
bluetoothctl <<< "devices"

echo ""
echo "============================================"
echo "[3] Adapter state RIGHT NOW"
echo "============================================"
bluetoothctl <<< "show"

echo ""
echo "============================================"
echo "[4] Active BLE connections (hcitool)"
echo "============================================"
hcitool lescan &
SCAN_PID=$!
sleep 2
kill $SCAN_PID 2>/dev/null

echo ""
echo "============================================"
echo "[5] /etc/bluetooth/main.conf"
echo "============================================"
cat /etc/bluetooth/main.conf

echo ""
echo "============================================"
echo "[6] bluetoothd journal (last 50 lines)"
echo "============================================"
journalctl -u bluetooth --no-pager -n 50 2>/dev/null || dmesg | grep -i blue | tail -30

echo ""
echo "============================================"
echo "[7] Any other processes using bluetooth?"
echo "============================================"
ps aux | grep -iE "blue|hci|ble|dbus" | grep -v grep

echo ""
echo "============================================"
echo "[8] D-Bus bluetoothd objects (what's actually registered)"
echo "============================================"
python3 -c "
import dbus
bus = dbus.SystemBus()
om = dbus.Interface(bus.get_object('org.bluez', '/'), 'org.freedesktop.DBus.ObjectManager')
objects = om.GetManagedObjects()
for path, ifaces in sorted(objects.items()):
    print(f'{path}')
    for iface, props in ifaces.items():
        print(f'    {iface}')
        for k,v in props.items():
            print(f'        {k} = {v}')
"

echo ""
echo "============================================"
echo "[9] Unpair ALL devices via bluetoothctl"
echo "============================================"
bluetoothctl <<< "devices" | awk '{print $2}' | while read mac; do
    [ -n "$mac" ] && echo "Removing $mac" && bluetoothctl <<< "remove $mac"
done

echo ""
echo "============================================"
echo "[10] Verify devices list is now empty"
echo "============================================"
bluetoothctl <<< "devices"

echo ""
echo "============================================"
echo "[11] Restart bluetoothd cleanly"
echo "============================================"
systemctl stop bluetooth
sleep 2
systemctl start bluetooth
sleep 2
systemctl status bluetooth

echo ""
echo "============================================"
echo "DONE - paste all output above"
echo "============================================"
