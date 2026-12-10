#!/bin/bash
# ============================================================
# Run this on the BeagleBone BEFORE running the python script.
# It fixes the headset auto-connecting and stealing the adapter.
# ============================================================

echo "============================================"
echo "Step 1: Show all paired/known devices"
echo "============================================"
bluetoothctl <<< "devices"

echo ""
echo "============================================"
echo "Step 2: Show adapter info"
echo "============================================"
bluetoothctl <<< "show"

echo ""
echo "============================================"
echo "Step 3: Check BlueZ config"
echo "============================================"
cat /etc/bluetooth/main.conf 2>/dev/null || echo "(no main.conf found)"

echo ""
echo "============================================"
echo "Step 4: Check if bluetoothd has any auto-connect agent"
echo "============================================"
ps aux | grep -i blue
systemctl status bluetooth 2>/dev/null || service bluetooth status 2>/dev/null

echo ""
echo "============================================"
echo "Step 5: Remove ALL paired devices (fixes auto-reconnect)"
echo "============================================"
# Get all device MACs and remove them one by one
bluetoothctl <<< "devices" | while read -r line; do
    mac=$(echo "$line" | awk '{print $2}')
    if [ -n "$mac" ]; then
        echo "  Removing device: $mac"
        bluetoothctl <<< "remove $mac"
    fi
done

echo ""
echo "============================================"
echo "Step 6: Disable discoverable/pairable so nothing connects on its own"
echo "============================================"
bluetoothctl << 'BTEOF'
power on
discoverable off
pairable off
BTEOF

echo ""
echo "============================================"
echo "Step 7: Edit /etc/bluetooth/main.conf to prevent auto-reconnect"
echo "============================================"
# Backup original
cp /etc/bluetooth/main.conf /etc/bluetooth/main.conf.bak 2>/dev/null

# Write a clean config that disables all auto behaviour
cat > /etc/bluetooth/main.conf << 'CONF'
[General]
Name = %h
Class = 0x000000
DiscoverableTimeout = 0
Discoverable = false
Pairable = false
PairableTimeout = 0

[Policy]
# Don't auto-connect to anything
AutoConnectDisabled = true
CONF

echo "  Config written. Restarting bluetoothd..."
systemctl restart bluetooth 2>/dev/null || service bluetooth restart 2>/dev/null
sleep 2

echo ""
echo "============================================"
echo "DONE. Now run your python script."
echo "The script itself sets Discoverable/Pairable ON,"
echo "so it will work correctly when you start it."
echo "============================================"
