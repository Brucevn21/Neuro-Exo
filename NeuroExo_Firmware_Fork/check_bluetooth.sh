#!/bin/bash

echo "===== Bluetooth Diagnostic ====="
echo ""

echo "1. Checking if Bluetooth adapter exists..."
hciconfig -a
echo ""

echo "2. Checking Bluetooth service status..."
systemctl status bluetooth | head -10
echo ""

echo "3. Checking if adapter is up..."
hciconfig hci0
echo ""

echo "4. Checking if bluetoothd is running..."
ps aux | grep bluetoothd | grep -v grep
echo ""

echo "5. Checking D-Bus connection..."
dbus-send --system --print-reply --dest=org.bluez / org.freedesktop.DBus.Introspectable.Introspect | head -20
echo ""

echo "===== End Diagnostic ====="
