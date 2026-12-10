#!/bin/bash
# Run as: sudo bash revert.sh
#
# IMPORTANT: On your iPhone FIRST do:
#   Settings > Bluetooth > tap (i) next to "BBB-Keyboard" > Forget This Device
#
# THEN run this script.

echo "=== [1] Reset adapter Alias back to beagleboneBLE ==="
python3 -c "
import dbus
bus = dbus.SystemBus()
adapter = dbus.Interface(
    bus.get_object('org.bluez', '/org/bluez/hci0'),
    'org.freedesktop.DBus.Properties'
)
# Reset the Alias that got clobbered by the advertisement LocalName
adapter.Set('org.bluez.Adapter1', 'Alias', 'beagleboneBLE')
print('  Alias set to: beagleboneBLE')

# Also read it back to confirm
alias = adapter.Get('org.bluez.Adapter1', 'Alias')
print(f'  Confirmed Alias is now: {alias}')
"

echo ""
echo "=== [2] Remove ALL paired devices from disk ==="
# Find the adapter MAC and nuke its pairing storage
BDADDR=$(python3 -c "
import dbus
bus = dbus.SystemBus()
p = dbus.Interface(bus.get_object('org.bluez','/org/bluez/hci0'), 'org.freedesktop.DBus.Properties')
print(p.Get('org.bluez.Adapter1','Address'))
")
echo "  Adapter BD_ADDR: $BDADDR"
STORAGE="/var/lib/bluetooth/$BDADDR"
echo "  Storage path: $STORAGE"
if [ -d "$STORAGE" ]; then
    echo "  Before:"
    ls "$STORAGE"
    # Remove every device subfolder
    find "$STORAGE" -mindepth 1 -maxdepth 1 -type d -exec rm -rf {} \;
    echo "  After:"
    ls "$STORAGE"
else
    echo "  WARNING: $STORAGE not found. Searching..."
    find /var/lib/bluetooth -type d
fi

echo ""
echo "=== [3] Stop bluetoothd, then restart ==="
systemctl stop bluetooth
sleep 2
systemctl start bluetooth
sleep 2

echo ""
echo "=== [4] Verify adapter state ==="
python3 -c "
import dbus
bus = dbus.SystemBus()
p = dbus.Interface(bus.get_object('org.bluez','/org/bluez/hci0'), 'org.freedesktop.DBus.Properties')
print(f'  Name:         {p.Get(\"org.bluez.Adapter1\", \"Name\")}')
print(f'  Alias:        {p.Get(\"org.bluez.Adapter1\", \"Alias\")}')
print(f'  Powered:      {p.Get(\"org.bluez.Adapter1\", \"Powered\")}')
print(f'  Discoverable: {p.Get(\"org.bluez.Adapter1\", \"Discoverable\")}')
print(f'  Pairable:     {p.Get(\"org.bluez.Adapter1\", \"Pairable\")}')
"

echo ""
echo "=== [5] Confirm no devices paired ==="
bluetoothctl <<< "devices"

echo ""
echo "=== [6] Confirm bluealsa is dead ==="
ps aux | grep bluealsa | grep -v grep && echo "WARNING: bluealsa running!" || echo "OK: no bluealsa"

echo ""
echo "============================================"
echo "DONE."
echo ""
echo "Now on your iPhone:"
echo "  1. Make sure BBB-Keyboard is forgotten (Settings > Bluetooth)"
echo "  2. Then run your python script"
echo "  3. Then pair fresh from the iPhone"
echo "============================================"
