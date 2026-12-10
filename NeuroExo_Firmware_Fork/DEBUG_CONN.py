#!/usr/bin/env python3
"""
BLE HID Keyboard Advertiser for iOS — CORRECTED VERSION
Properly initializes D-Bus event loop before registration
"""

import dbus
import dbus.service
import dbus.mainloop.glib
from gi.repository import GLib
import sys
import signal
import socket
import os
import threading
import time

# Initialize D-Bus BEFORE anything else
dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)

# ---------------------------------------------------------------------------
# D-Bus / BlueZ interface constants
# ---------------------------------------------------------------------------
BLUEZ_SERVICE_NAME           = 'org.bluez'
GATT_MANAGER_IFACE           = 'org.bluez.GattManager1'
LE_ADVERTISING_MANAGER_IFACE = 'org.bluez.LEAdvertisingManager1'
ADAPTER_IFACE                = 'org.bluez.Adapter1'
DBUS_OM_IFACE                = 'org.freedesktop.DBus.ObjectManager'
DBUS_PROP_IFACE              = 'org.freedesktop.DBus.Properties'
GATT_SERVICE_IFACE           = 'org.bluez.GattService1'
GATT_CHRC_IFACE              = 'org.bluez.GattCharacteristic1'
GATT_DESC_IFACE              = 'org.bluez.GattDescriptor1'
ADVERTISING_IFACE            = 'org.bluez.LEAdvertisement1'

def full_uuid(short):
    return f"0000{short}-0000-1000-8000-00805f9b34fb"

HID_SERVICE_UUID             = full_uuid("1812")
BATTERY_SERVICE_UUID         = full_uuid("180f")
HID_INFORMATION_UUID         = full_uuid("2a4a")
HID_REPORT_MAP_UUID          = full_uuid("2a4b")
HID_CONTROL_POINT_UUID       = full_uuid("2a4c")
HID_REPORT_UUID              = full_uuid("2a4d")
HID_PROTOCOL_MODE_UUID       = full_uuid("2a4e")
BATTERY_LEVEL_UUID           = full_uuid("2a19")
CCCD_UUID                    = full_uuid("2902")
REPORT_REFERENCE_UUID        = full_uuid("2908")

KEY_A = 0x04
KEY_ENTER = 0x28
MOD_NONE = 0x00

mainloop = None
hid_report_chrc = None
connected = False
SOCKET_PATH = "/tmp/hid_keyboard.sock"


# ===========================================================================
# KEYSTROKE SENDER
# ===========================================================================

def _emit_report(report_bytes):
    global hid_report_chrc
    
    if hid_report_chrc is None:
        return
    
    hid_report_chrc.value = list(report_bytes)
    
    try:
        hid_report_chrc.PropertiesChanged(
            GATT_CHRC_IFACE,
            {'Value': dbus.Array(report_bytes, signature='y')},
            []
        )
    except Exception as e:
        print(f"Error emitting signal: {e}")


def send_keystroke(keycode, modifier=MOD_NONE):
    global hid_report_chrc, connected
    
    if hid_report_chrc is None or not connected:
        return False

    _emit_report([0x01, modifier, 0x00, keycode, 0x00, 0x00, 0x00, 0x00, 0x00])
    time.sleep(0.05)
    _emit_report([0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
    time.sleep(0.05)
    
    print(f"✅ Keystroke sent: 0x{keycode:02x}")
    return True


# ===========================================================================
# SOCKET LISTENER
# ===========================================================================

def socket_listener():
    if os.path.exists(SOCKET_PATH):
        os.unlink(SOCKET_PATH)

    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(SOCKET_PATH)
    os.chmod(SOCKET_PATH, 0o666)
    srv.listen(5)
    print(f"🔌 Listening on {SOCKET_PATH}\n")

    while True:
        try:
            conn, _ = srv.accept()
        except:
            break

        try:
            data = conn.recv(256).decode('utf-8').strip()
            conn.close()
            if not data:
                continue

            print(f"📨 Command: '{data}'")

            if data == "quit":
                if mainloop:
                    mainloop.quit()
                break
            elif data == "click":
                send_keystroke(KEY_ENTER)
            elif data.startswith("press:"):
                parts = data.split(":")
                keycode = int(parts[1], 16)
                modifier = int(parts[2], 16) if len(parts) > 2 else MOD_NONE
                send_keystroke(keycode, modifier)
        except Exception as e:
            print(f"Error: {e}")

    srv.close()


# ===========================================================================
# GATT DESCRIPTOR
# ===========================================================================

class Descriptor(dbus.service.Object):
    def __init__(self, uuid, flags, index, chrc, bus):
        self.path = chrc.get_path() + "/desc" + str(index)
        self.bus = bus
        self.uuid = uuid
        self.flags = flags
        self.chrc = chrc
        self.value = [0x00, 0x00]
        dbus.service.Object.__init__(self, bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    def get_properties(self):
        return {
            GATT_DESC_IFACE: {
                "UUID": self.uuid,
                "Characteristic": self.chrc.get_path(),
                "Flags": self.flags
            }
        }

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="s", out_signature="a{sv}")
    def GetAll(self, interface):
        if interface != GATT_DESC_IFACE:
            raise dbus.exceptions.DBusException("Invalid interface")
        return self.get_properties()[GATT_DESC_IFACE]

    @dbus.service.method(GATT_DESC_IFACE, in_signature="a{sv}", out_signature="ay")
    def ReadValue(self, options):
        return dbus.Array(self.value, signature='y')

    @dbus.service.method(GATT_DESC_IFACE, in_signature="aya{sv}")
    def WriteValue(self, value, options):
        self.value = list(value)
        if self.uuid == CCCD_UUID:
            enabled = (len(self.value) >= 2 and self.value[0] == 0x01)
            if enabled:
                self.chrc.StartNotify()
            else:
                self.chrc.StopNotify()


class ReportReferenceDescriptor(Descriptor):
    def __init__(self, report_id, report_type, index, chrc, bus):
        super().__init__(REPORT_REFERENCE_UUID, ["read"], index, chrc, bus)
        self.value = [report_id, report_type]


# ===========================================================================
# GATT CHARACTERISTIC
# ===========================================================================

class Characteristic(dbus.service.Object):
    def __init__(self, uuid, flags, index, service, bus):
        self.path = service.get_path() + "/char" + str(index)
        self.bus = bus
        self.uuid = uuid
        self.flags = flags
        self.service = service
        self.value = []
        self.notifying = False
        self.descriptors = []
        dbus.service.Object.__init__(self, bus, self.path)

        if "notify" in flags or "indicate" in flags:
            cccd = Descriptor(CCCD_UUID, ["read", "write"], 0, self, bus)
            self.descriptors.append(cccd)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    def get_properties(self):
        props = {
            GATT_CHRC_IFACE: {
                "UUID": self.uuid,
                "Service": self.service.get_path(),
                "Flags": self.flags
            }
        }
        if self.descriptors:
            props[GATT_CHRC_IFACE]["Descriptors"] = \
                dbus.Array([d.get_path() for d in self.descriptors], signature='o')
        return props

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="s", out_signature="a{sv}")
    def GetAll(self, interface):
        if interface != GATT_CHRC_IFACE:
            raise dbus.exceptions.DBusException("Invalid interface")
        return self.get_properties()[GATT_CHRC_IFACE]

    @dbus.service.method(GATT_CHRC_IFACE, in_signature="a{sv}", out_signature="ay")
    def ReadValue(self, options):
        return dbus.Array(self.value, signature='y')

    @dbus.service.method(GATT_CHRC_IFACE, in_signature="aya{sv}")
    def WriteValue(self, value, options):
        self.value = list(value)

    @dbus.service.method(GATT_CHRC_IFACE)
    def StartNotify(self):
        if self.notifying:
            return
        self.notifying = True
        print("🔔 CONNECTED!")
        on_ipad_connected()

    @dbus.service.method(GATT_CHRC_IFACE)
    def StopNotify(self):
        if not self.notifying:
            return
        self.notifying = False
        print("🔕 DISCONNECTED")
        on_ipad_disconnected()

    @dbus.service.signal(DBUS_PROP_IFACE, signature='sa{sv}as')
    def PropertiesChanged(self, interface, changed, invalidated):
        pass


# ===========================================================================
# HID CHARACTERISTICS
# ===========================================================================

class HIDInformationCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_INFORMATION_UUID, ["read"], index, service, bus)
        self.value = [0x11, 0x01, 0x00, 0x03]

class HIDProtocolModeCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_PROTOCOL_MODE_UUID, ["read", "write-without-response"], index, service, bus)
        self.value = [0x01]

class HIDReportMapCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_REPORT_MAP_UUID, ["read"], index, service, bus)
        self.value = [
            0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x01,
            0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00,
            0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
            0x95, 0x01, 0x75, 0x08, 0x81, 0x01, 0x95, 0x06,
            0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07,
            0x19, 0x00, 0x29, 0x65, 0x81, 0x00, 0xC0,
        ]

class HIDControlPointCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_CONTROL_POINT_UUID, ["write-without-response"], index, service, bus)

class HIDReportCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_REPORT_UUID, ["read", "notify", "write"], index, service, bus)
        self.value = [0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]

class BatteryLevelCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(BATTERY_LEVEL_UUID, ["read", "notify"], index, service, bus)
        self.value = [100]
        self.descriptors.append(ReportReferenceDescriptor(0x01, 0x01, 1, self, bus))


# ===========================================================================
# CONNECTION HANDLERS
# ===========================================================================

def on_ipad_connected():
    global connected
    connected = True

def on_ipad_disconnected():
    global connected
    connected = False


# ===========================================================================
# GATT SERVICE
# ===========================================================================

class Service(dbus.service.Object):
    PATH_BASE = '/org/bluez/hid/service'

    def __init__(self, index, uuid, bus):
        self.path = self.PATH_BASE + str(index)
        self.bus = bus
        self.uuid = uuid
        self.primary = True
        self.characteristics = []
        dbus.service.Object.__init__(self, bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    def get_properties(self):
        return {
            GATT_SERVICE_IFACE: {
                "UUID": self.uuid,
                "Primary": self.primary
            }
        }

    def add_characteristic(self, chrc):
        self.characteristics.append(chrc)


# ===========================================================================
# GATT APPLICATION
# ===========================================================================

class Application(dbus.service.Object):
    PATH_BASE = '/org/bluez/hid/app'

    def __init__(self, bus):
        self.path = self.PATH_BASE
        self.services = []
        dbus.service.Object.__init__(self, bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    def add_service(self, service):
        self.services.append(service)

    @dbus.service.method(DBUS_OM_IFACE, out_signature='a{oa{sa{sv}}}')
    def GetManagedObjects(self):
        response = {}
        for service in self.services:
            response[service.get_path()] = service.get_properties()
            for chrc in service.characteristics:
                response[chrc.get_path()] = chrc.get_properties()
                for desc in getattr(chrc, 'descriptors', []):
                    response[desc.get_path()] = desc.get_properties()
        return response


# ===========================================================================
# BLE ADVERTISEMENT
# ===========================================================================

class HIDAdvertisement(dbus.service.Object):
    PATH_BASE = '/org/bluez/hid/advertisement'

    def __init__(self, bus, index):
        self.path = self.PATH_BASE + str(index)
        self.bus = bus
        self.service_uuids = [HID_SERVICE_UUID]
        self.local_name = "BBB-Keyboard-BLE"
        self.include_tx_power = True
        dbus.service.Object.__init__(self, bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="ss", out_signature="v")
    def Get(self, interface, prop):
        if interface != ADVERTISING_IFACE:
            raise dbus.exceptions.DBusException("Invalid interface")
        props = self._get_props()
        if prop in props:
            return props[prop]
        raise dbus.exceptions.DBusException(f"Unknown property: {prop}")

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="s", out_signature="a{sv}")
    def GetAll(self, interface):
        if interface != ADVERTISING_IFACE:
            raise dbus.exceptions.DBusException("Invalid interface")
        return self._get_props()

    def _get_props(self):
        return {
            "Type": "peripheral",
            "ServiceUUIDs": dbus.Array(self.service_uuids, signature="s"),
            "LocalName": self.local_name,
            "IncludeTxPower": self.include_tx_power
        }

    @dbus.service.method(ADVERTISING_IFACE)
    def Release(self):
        pass


# ===========================================================================
# MAIN
# ===========================================================================

def main():
    global mainloop, hid_report_chrc

    signal.signal(signal.SIGINT, lambda s, f: cleanup_and_exit())

    print("🎹 BLE HID Keyboard\n")

    bus = dbus.SystemBus()

    # Find adapter
    om = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, "/"), DBUS_OM_IFACE)
    objects = om.GetManagedObjects()

    adapter_path = None
    for path, ifaces in objects.items():
        if GATT_MANAGER_IFACE in ifaces and LE_ADVERTISING_MANAGER_IFACE in ifaces:
            adapter_path = path
            break

    if not adapter_path:
        print("❌ No adapter with GATT+LEAdvertising found")
        print("Available objects:")
        for path, ifaces in objects.items():
            print(f"  {path}")
            for iface in ifaces:
                print(f"    - {iface}")
        return

    print(f"📡 Adapter: {adapter_path}\n")

    # Power on
    adapter_props = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, adapter_path), DBUS_PROP_IFACE)
    adapter_props.Set(ADAPTER_IFACE, "Powered", dbus.Boolean(True, variant_level=1))
    adapter_props.Set(ADAPTER_IFACE, "Discoverable", dbus.Boolean(True, variant_level=1))
    print("✅ Adapter powered\n")

    # Build GATT app
    app = Application(bus)
    hid_svc = Service(0, HID_SERVICE_UUID, bus)
    hid_svc.add_characteristic(HIDInformationCharacteristic(0, hid_svc, bus))
    hid_svc.add_characteristic(HIDReportMapCharacteristic(1, hid_svc, bus))
    hid_svc.add_characteristic(HIDProtocolModeCharacteristic(2, hid_svc, bus))

    report_chrc = HIDReportCharacteristic(3, hid_svc, bus)
    hid_svc.add_characteristic(report_chrc)
    hid_report_chrc = report_chrc

    hid_svc.add_characteristic(HIDControlPointCharacteristic(4, hid_svc, bus))
    app.add_service(hid_svc)

    bat_svc = Service(1, BATTERY_SERVICE_UUID, bus)
    bat_svc.add_characteristic(BatteryLevelCharacteristic(0, bat_svc, bus))
    app.add_service(bat_svc)

    # Register GATT
    gatt_manager = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, adapter_path), GATT_MANAGER_IFACE)
    print("🔄 Registering GATT...")
    
    try:
        gatt_manager.RegisterApplication(
            app.get_path(), {},
            reply_handler=lambda: print("✅ GATT registered\n"),
            error_handler=lambda e: error_handler(f"GATT: {e}")
        )
    except Exception as e:
        print(f"❌ Error registering GATT: {e}")
        return

    # Register Advertisement
    ad_manager = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, adapter_path), LE_ADVERTISING_MANAGER_IFACE)
    print("🔄 Registering advertisement...")
    advertisement = HIDAdvertisement(bus, 0)
    
    try:
        ad_manager.RegisterAdvertisement(
            advertisement.get_path(), {},
            reply_handler=lambda: print("✅ Advertising!\n"),
            error_handler=lambda e: error_handler(f"Advertisement: {e}")
        )
    except Exception as e:
        print(f"❌ Error registering advertisement: {e}")
        return

    # Start socket listener
    sock_thread = threading.Thread(target=socket_listener, daemon=True)
    sock_thread.start()

    # Main loop
    global mainloop
    mainloop = GLib.MainLoop()
    print("⏳ Running main loop...\n")
    mainloop.run()


def error_handler(msg):
    print(f"❌ {msg}")
    if mainloop:
        mainloop.quit()


def cleanup_and_exit():
    print("\n🛑 Shutting down...")
    if os.path.exists(SOCKET_PATH):
        os.unlink(SOCKET_PATH)
    if mainloop:
        mainloop.quit()
    sys.exit(0)


if __name__ == "__main__":
    main()
