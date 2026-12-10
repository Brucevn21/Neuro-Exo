#!/usr/bin/env python3
"""
BLE HID Keyboard Advertiser for iOS - WORKING VERSION
NO Appearance field - this is the key to avoiding iOS security requirements
"""

import dbus
import dbus.service
import dbus.mainloop.glib
from gi.repository import GLib
import signal
import socket
import os
import threading
import time

# D-Bus / BlueZ interfaces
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

HID_SERVICE_UUID      = full_uuid("1812")
BATTERY_SERVICE_UUID  = full_uuid("180f")
HID_INFORMATION_UUID  = full_uuid("2a4a")
HID_REPORT_MAP_UUID   = full_uuid("2a4b")
HID_CONTROL_POINT_UUID= full_uuid("2a4c")
HID_REPORT_UUID       = full_uuid("2a4d")
BATTERY_LEVEL_UUID    = full_uuid("2a19")
CCCD_UUID             = full_uuid("2902")
REPORT_REFERENCE_UUID = full_uuid("2908")

# HID Keycodes
KEY_A = 0x04;  KEY_B = 0x05;  KEY_C = 0x06;  KEY_D = 0x07
KEY_E = 0x08;  KEY_F = 0x09;  KEY_G = 0x0A;  KEY_H = 0x0B
KEY_I = 0x0C;  KEY_J = 0x0D;  KEY_K = 0x0E;  KEY_L = 0x0F
KEY_M = 0x10;  KEY_N = 0x11;  KEY_O = 0x12;  KEY_P = 0x13
KEY_Q = 0x14;  KEY_R = 0x15;  KEY_S = 0x16;  KEY_T = 0x17
KEY_U = 0x18;  KEY_V = 0x19;  KEY_W = 0x1A;  KEY_X = 0x1B
KEY_Y = 0x1C;  KEY_Z = 0x1D
KEY_1 = 0x1E;  KEY_2 = 0x1F;  KEY_3 = 0x20;  KEY_4 = 0x21
KEY_5 = 0x22;  KEY_6 = 0x23;  KEY_7 = 0x24;  KEY_8 = 0x25
KEY_9 = 0x26;  KEY_0 = 0x27
KEY_ENTER     = 0x28
KEY_ESC       = 0x29
KEY_TAB       = 0x2B
KEY_BACKSPACE = 0x2A
KEY_SPACE     = 0x2C
MOD_NONE   = 0x00
MOD_LSHIFT = 0x02

# Globals
mainloop         = None
connected        = False
hid_report_chrc  = None
SOCKET_PATH      = "/tmp/hid_keyboard.sock"


# ===========================================================================
# Keystroke sender
# ===========================================================================
def send_keystroke(keycode, modifier=MOD_NONE):
    """Send a single keystroke to the connected iPhone"""
    if hid_report_chrc is None or not connected:
        return False

    # Key DOWN
    value = dbus.Array(
        [0x01, modifier, 0x00, keycode, 0x00, 0x00, 0x00, 0x00, 0x00],
        signature='y'
    )
    hid_report_chrc.value = list(value)
    hid_report_chrc.PropertiesChanged(GATT_CHRC_IFACE, {'Value': value}, [])
    
    time.sleep(0.02)  # Small delay between down and up

    # Key UP
    value = dbus.Array(
        [0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
        signature='y'
    )
    hid_report_chrc.value = list(value)
    hid_report_chrc.PropertiesChanged(GATT_CHRC_IFACE, {'Value': value}, [])
    
    print(f"✅ Keystroke sent: keycode=0x{keycode:02x} modifier=0x{modifier:02x}")
    return True


# ===========================================================================
# Unix socket listener - receives commands from C++
# ===========================================================================
def socket_listener():
    """
    Listen for commands:
        press:<keycode>:<modifier>  e.g. press:0x0c:0x02 for capital I
        click                       sends Enter
        quit                        shutdown
    """
    if os.path.exists(SOCKET_PATH):
        os.unlink(SOCKET_PATH)

    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(SOCKET_PATH)
    os.chmod(SOCKET_PATH, 0o666)
    srv.listen(5)
    print(f"🔌 Listening on {SOCKET_PATH}")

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
                keycode  = int(parts[1], 16)
                modifier = int(parts[2], 16) if len(parts) > 2 else MOD_NONE
                send_keystroke(keycode, modifier)
        except Exception as e:
            print(f"⚠️  Error: {e}")

    srv.close()
    if os.path.exists(SOCKET_PATH):
        os.unlink(SOCKET_PATH)


# ===========================================================================
# BLE Classes - NO APPEARANCE FIELD (this is critical!)
# ===========================================================================
class HIDAdvertisement(dbus.service.Object):
    def __init__(self, bus, index):
        self.path = '/org/bluez/hid/advertisement' + str(index)
        self.bus  = bus
        self.service_uuids  = [HID_SERVICE_UUID]
        self.local_name     = "BBB-HID-Keyboard"
        self.include_tx_power = True
        # CRITICAL: NO Appearance field! This prevents iOS from enforcing HID security
        dbus.service.Object.__init__(self, bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="ss", out_signature="v")
    def Get(self, interface, prop):
        if interface != ADVERTISING_IFACE:
            raise dbus.exceptions.DBusException("Invalid interface")
        props = {
            "Type": "peripheral",
            "ServiceUUIDs": dbus.Array(self.service_uuids, signature="s"),
            "LocalName": self.local_name,
            "IncludeTxPower": self.include_tx_power
        }
        if prop in props:
            return props[prop]
        raise dbus.exceptions.DBusException(f"Unknown property: {prop}")

    @dbus.service.method(DBUS_PROP_IFACE, in_signature="s", out_signature="a{sv}")
    def GetAll(self, interface):
        if interface != ADVERTISING_IFACE:
            raise dbus.exceptions.DBusException("Invalid interface")
        return {
            "Type": "peripheral",
            "ServiceUUIDs": dbus.Array(self.service_uuids, signature="s"),
            "LocalName": self.local_name,
            "IncludeTxPower": self.include_tx_power
        }

    @dbus.service.method(ADVERTISING_IFACE)
    def Release(self):
        pass


class Application(dbus.service.Object):
    def __init__(self, bus):
        self.path = '/org/bluez/hid/app'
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


class Service(dbus.service.Object):
    def __init__(self, index, uuid, bus):
        self.path = '/org/bluez/hid/service' + str(index)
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


class ReportReferenceDescriptor(Descriptor):
    """Report Reference - tells iOS this is an Input Report"""
    def __init__(self, index, chrc, bus):
        super().__init__(REPORT_REFERENCE_UUID, ["read"], index, chrc, bus)
        self.value = [0x01, 0x01]  # Report ID=1, Type=Input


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
        global connected
        if not self.notifying:
            self.notifying = True
            connected = True
            print("✅ iPhone CONNECTED")

    @dbus.service.method(GATT_CHRC_IFACE)
    def StopNotify(self):
        global connected
        if self.notifying:
            self.notifying = False
            connected = False
            print("⚠️  iPhone disconnected")

    @dbus.service.signal(DBUS_PROP_IFACE, signature='sa{sv}as')
    def PropertiesChanged(self, interface, changed, invalidated):
        pass


class HIDInformationCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_INFORMATION_UUID, ["read"], index, service, bus)
        self.value = [0x11, 0x01, 0x00, 0x03]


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
        super().__init__(HID_REPORT_UUID, ["read", "notify"], index, service, bus)
        self.value = [0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
        
        # Add Report Reference Descriptor
        report_ref = ReportReferenceDescriptor(1, self, bus)
        self.descriptors.append(report_ref)


class BatteryLevelCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(BATTERY_LEVEL_UUID, ["read", "notify"], index, service, bus)
        self.value = [100]


def signal_handler(sig, frame):
    print("\n🛑 Shutting down…")
    if os.path.exists(SOCKET_PATH):
        os.unlink(SOCKET_PATH)
    if mainloop:
        mainloop.quit()


# ===========================================================================
# Main
# ===========================================================================
def main():
    global mainloop, hid_report_chrc

    signal.signal(signal.SIGINT, signal_handler)

    print("=" * 60)
    print("🎹 BLE HID Keyboard for iPhone - WORKING VERSION")
    print("=" * 60)
    print("Device: beagleboneBLE")
    print("NOTE: No Appearance field - bypasses iOS security check")
    print("=" * 60 + "\n")

    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()

    om = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, "/"), DBUS_OM_IFACE)
    objects = om.GetManagedObjects()

    adapter_path = None
    for path, ifaces in objects.items():
        if GATT_MANAGER_IFACE in ifaces and LE_ADVERTISING_MANAGER_IFACE in ifaces:
            adapter_path = path
            break

    if not adapter_path:
        print("❌ No Bluetooth adapter found")
        return

    print(f"📡 Using adapter: {adapter_path}")

    adapter_props = dbus.Interface(
        bus.get_object(BLUEZ_SERVICE_NAME, adapter_path),
        DBUS_PROP_IFACE
    )
    adapter_props.Set(ADAPTER_IFACE, "Powered", dbus.Boolean(True, variant_level=1))
    adapter_props.Set(ADAPTER_IFACE, "Discoverable", dbus.Boolean(True, variant_level=1))
    adapter_props.Set(ADAPTER_IFACE, "Pairable", dbus.Boolean(True, variant_level=1))
    print("✅ Adapter configured")

    # Build GATT application
    app = Application(bus)

    hid_svc = Service(0, HID_SERVICE_UUID, bus)
    hid_svc.add_characteristic(HIDInformationCharacteristic(0, hid_svc, bus))
    hid_svc.add_characteristic(HIDReportMapCharacteristic(1, hid_svc, bus))
    
    report_chrc = HIDReportCharacteristic(2, hid_svc, bus)
    hid_svc.add_characteristic(report_chrc)
    hid_report_chrc = report_chrc
    
    hid_svc.add_characteristic(HIDControlPointCharacteristic(3, hid_svc, bus))
    app.add_service(hid_svc)

    bat_svc = Service(1, BATTERY_SERVICE_UUID, bus)
    bat_svc.add_characteristic(BatteryLevelCharacteristic(0, bat_svc, bus))
    app.add_service(bat_svc)

    # Register GATT
    gatt_manager = dbus.Interface(
        bus.get_object(BLUEZ_SERVICE_NAME, adapter_path),
        GATT_MANAGER_IFACE
    )

    def on_app_registered():
        print("✅ GATT services registered")
    def on_app_error(error):
        print(f"❌ GATT failed: {error}")
        mainloop.quit()

    gatt_manager.RegisterApplication(app.get_path(), {},
        reply_handler=on_app_registered, error_handler=on_app_error)

    # Register Advertisement
    ad_manager = dbus.Interface(
        bus.get_object(BLUEZ_SERVICE_NAME, adapter_path),
        LE_ADVERTISING_MANAGER_IFACE
    )
    advertisement = HIDAdvertisement(bus, 0)

    def on_ad_registered():
        print("✅ Now advertising as beagleboneBLE")
        print("\n" + "=" * 60)
        print("📱 On iPhone:")
        print("   Settings → Bluetooth → beagleboneBLE → Connect")
        print("   Open Notes and test with: python3 test_keystroke.py")
        print("=" * 60)
        print("⏳ Waiting for connection…\n")

    def on_ad_error(error):
        print(f"❌ Advertisement failed: {error}")
        mainloop.quit()

    ad_manager.RegisterAdvertisement(advertisement.get_path(), {},
        reply_handler=on_ad_registered, error_handler=on_ad_error)

    # Start socket listener
    sock_thread = threading.Thread(target=socket_listener, daemon=True)
    sock_thread.start()

    mainloop = GLib.MainLoop()
    try:
        mainloop.run()
    except KeyboardInterrupt:
        signal_handler(None, None)


if __name__ == "__main__":
    main()
