#!/usr/bin/env python3
"""Send N packets to the Nano as fast as possible using only BlueZ (D-Bus).

Setup on the BeagleBone:  sudo apt install python3-dbus python3-gi
Usage:  python3 ble_blast.py AA:BB:CC:DD:EE:FF [count]
Scan first if needed:  bluetoothctl scan on   (look for "BleBlast")
"""
import os, select, struct, sys, time
import dbus, dbus.mainloop.glib
from gi.repository import GLib

DATA_UUID = "b7e22001-6a2b-4f10-9c31-8b674045a901"
REPORT_UUID = "b7e22002-6a2b-4f10-9c31-8b674045a901"
PAYLOAD = 20

dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
bus = dbus.SystemBus()
mac = sys.argv[1]
total = int(sys.argv[2]) if len(sys.argv) > 2 else 5000

manager = dbus.Interface(bus.get_object("org.bluez", "/"), "org.freedesktop.DBus.ObjectManager")
dev_path = next((p for p, i in manager.GetManagedObjects().items()
                 if i.get("org.bluez.Device1", {}).get("Address", "").upper() == mac.upper()), None)
if not dev_path:
    sys.exit("Device not known to BlueZ; run 'bluetoothctl scan on' first")

device = dbus.Interface(bus.get_object("org.bluez", dev_path), "org.bluez.Device1")
props = dbus.Interface(bus.get_object("org.bluez", dev_path), "org.freedesktop.DBus.Properties")
device.Connect()
while not props.Get("org.bluez.Device1", "ServicesResolved"):
    time.sleep(0.1)

def find_char(uuid):
    for p, i in manager.GetManagedObjects().items():
        c = i.get("org.bluez.GattCharacteristic1")
        if c and p.startswith(dev_path) and c["UUID"].lower() == uuid:
            return p
    sys.exit("characteristic %s not found" % uuid)

data_path, report_path = find_char(DATA_UUID), find_char(REPORT_UUID)
report = {}
loop = GLib.MainLoop()

def on_change(iface, changed, _inv):
    if "Value" in changed and len(changed["Value"]) == 8:
        report["count"], report["seq"] = struct.unpack(">II", bytes(changed["Value"]))
        loop.quit()

bus.add_signal_receiver(on_change, "PropertiesChanged", "org.freedesktop.DBus.Properties",
                        path=report_path)
dbus.Interface(bus.get_object("org.bluez", report_path),
               "org.bluez.GattCharacteristic1").StartNotify()

fd, mtu = dbus.Interface(bus.get_object("org.bluez", data_path),
                         "org.bluez.GattCharacteristic1").AcquireWrite({})
fd = fd.take()
print("link MTU %d, sending %d x %d bytes" % (mtu, total, PAYLOAD))

start = time.time()
for seq in range(1, total + 1):
    pkt = struct.pack(">I", seq) + bytes(PAYLOAD - 4)
    while True:
        try:
            os.write(fd, pkt)
            break
        except BlockingIOError:
            select.select([], [fd], [])
elapsed = time.time() - start
print("sent=%d in %.3fs (%.0f pkt/s)" % (total, elapsed, total / elapsed))

GLib.timeout_add_seconds(10, loop.quit)  # Nano reports ~2 s after the last packet
loop.run()
os.close(fd)

if report:
    print("Nano received=%d lastSeq=%d  lost=%d" % (report["count"], report["seq"],
                                                    total - report["count"]))
else:
    print("no report received")
