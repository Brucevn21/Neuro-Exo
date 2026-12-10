#!/bin/bash
# Run as: sudo bash fix.sh
# Then run your python keyboard script.

echo "=== [1] Killing and disabling bluealsa ==="
# This is what's stealing the adapter and blocking advertisements
systemctl stop bluealsa 2>/dev/null
systemctl disable bluealsa 2>/dev/null
killall bluealsa 2>/dev/null
sleep 1
# Verify it's dead
ps aux | grep bluealsa | grep -v grep && echo "WARNING: bluealsa still running!" || echo "OK: bluealsa is stopped"

echo ""
echo "=== [2] Writing valid main.conf for BlueZ 5.50 ==="
# The previous config had made-up keys that 5.50 doesn't recognize.
# Only use keys that actually exist in this version.
cat > /etc/bluetooth/main.conf << 'CONF'
[General]
Name = %h
Class = 0x000000
DiscoverableTimeout = 0

[Policy]
CONF
echo "OK: main.conf written"
cat /etc/bluetooth/main.conf

echo ""
echo "=== [3] Stopping bluetoothd ==="
systemctl stop bluetooth
sleep 2

echo ""
echo "=== [4] Removing ALL paired devices from disk ==="
# bluetoothctl "remove" doesn't always persist on 5.50.
# The actual pairing info is stored here — nuke it directly.
STORAGE_DIR="/var/lib/bluetooth/$(hciconfig hci0 bdaddr | awk '{print $2}' | tr '[:lower:]' '[:upper:]')"
echo "  Storage dir: $STORAGE_DIR"
if [ -d "$STORAGE_DIR" ]; then
    echo "  Contents before:"
    ls -la "$STORAGE_DIR"
    # Remove all device subdirectories (each MAC is a folder)
    for d in "$STORAGE_DIR"/??:??:??:??:??:??; do
        [ -d "$d" ] && echo "  Removing: $d" && rm -rf "$d"
    done
    echo "  Contents after:"
    ls -la "$STORAGE_DIR"
else
    echo "  Directory not found, trying alternate path..."
    # Some setups use lowercase
    STORAGE_DIR2="/var/lib/bluetooth/$(hciconfig hci0 bdaddr | awk '{print $2}')"
    echo "  Trying: $STORAGE_DIR2"
    if [ -d "$STORAGE_DIR2" ]; then
        for d in "$STORAGE_DIR2"/??:??:??:??:??:??; do
            [ -d "$d" ] && echo "  Removing: $d" && rm -rf "$d"
        done
    fi
    # Also just find and show all bluetooth storage
    echo "  All bluetooth storage on disk:"
    find /var/lib/bluetooth -type f 2>/dev/null
fi

echo ""
echo "=== [5] Restarting bluetoothd ==="
systemctl start bluetooth
sleep 2
systemctl status bluetooth

echo ""
echo "=== [6] Verify: no paired devices, no bluealsa ==="
bluetoothctl <<< "devices"
ps aux | grep bluealsa | grep -v grep && echo "WARNING: bluealsa back!" || echo "OK: no bluealsa"

echo ""
echo "=== [7] Verify: adapter state ==="
bluetoothctl <<< "show"

echo ""
echo "============================================"
echo "DONE. Now run your python keyboard script."
echo "============================================"
