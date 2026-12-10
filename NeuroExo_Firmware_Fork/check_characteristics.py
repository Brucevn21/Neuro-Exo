#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Check if CCCD is properly registered
"""

import dbus
import dbus.mainloop.glib
from gi.repository import GLib

BLUEZ_SERVICE_NAME = 'org.bluez'
DBUS_OM_IFACE = 'org.freedesktop.DBus.ObjectManager'

dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
bus = dbus.SystemBus()

om = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, "/"), DBUS_OM_IFACE)
objects = om.GetManagedObjects()

print("\n=== GATT Structure ===\n")

for path, ifaces in sorted(objects.items()):
    # Services
    if 'org.bluez.GattService1' in ifaces:
        uuid = ifaces['org.bluez.GattService1']['UUID']
        print(f"SERVICE: {path}")
        print(f"  UUID: {uuid}\n")
    
    # Characteristics
    if 'org.bluez.GattCharacteristic1' in ifaces:
        props = ifaces['org.bluez.GattCharacteristic1']
        uuid = props['UUID']
        flags = props.get('Flags', [])
        descriptors = props.get('Descriptors', [])
        
        print(f"  CHARACTERISTIC: {path}")
        print(f"    UUID: {uuid}")
        print(f"    Flags: {flags}")
        print(f"    Descriptors: {len(descriptors)}")
        for desc_path in descriptors:
            print(f"      - {desc_path}")
    
    # Descriptors
    if 'org.bluez.GattDescriptor1' in ifaces:
        props = ifaces['org.bluez.GattDescriptor1']
        uuid = props['UUID']
        flags = props.get('Flags', [])
        print(f"    DESCRIPTOR: {path}")
        print(f"      UUID: {uuid}")
        print(f"      Flags: {flags}\n")

print("\n=== END ===\n")
