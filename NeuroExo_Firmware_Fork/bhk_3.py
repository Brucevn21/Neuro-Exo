#!/usr/bin/env python3
"""
BLE HID Keyboard Advertiser for iOS — with keystroke sending
============================================================
Keystroke delivery works by:
  1. Updating the HID Report characteristic's Value
  2. Emitting a PropertiesChanged D-Bus signal on that characteristic
  BlueZ picks up the signal and pushes the notification to the connected client.

This script listens on a Unix domain socket at /tmp/hid_keyboard.sock
External processes (your C++ program, or the test script) connect to it
and send simple text commands:
    "press:<keycode>"     — press and release a single key
    "click"               — press and release Enter (useful as a generic "click" intent)
    "quit"                — shut down the script
"""

import dbus
import dbus.service
import dbus.mainloop.glib
from gi.repository import GLib
import subprocess
import sys
import signal
import socket
import os
import threading
import time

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

# ---------------------------------------------------------------------------
# Full 128-bit UUIDs
# ---------------------------------------------------------------------------
def full_uuid(short):
    return f"0000{short}-0000-1000-8000-00805f9b34fb"

HID_SERVICE_UUID             = full_uuid("1812")
BATTERY_SERVICE_UUID         = full_uuid("180f")
HID_INFORMATION_UUID         = full_uuid("2a4a")
HID_REPORT_MAP_UUID          = full_uuid("2a4b")
HID_CONTROL_POINT_UUID       = full_uuid("2a4c")
HID_REPORT_UUID              = full_uuid("2a4d")
HID_PROTOCOL_MODE_UUID       = full_uuid("2a4e")
HID_BOOT_KEYBOARD_INPUT_UUID     = full_uuid("2a22")
BATTERY_LEVEL_UUID           = full_uuid("2a19")
CCCD_UUID                    = full_uuid("2902")
REPORT_REFERENCE_UUID        = full_uuid("2908")

# ---------------------------------------------------------------------------
# HID Keycodes (USB HID Usage Page 0x07)
# ---------------------------------------------------------------------------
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
# Modifiers (go in modifier byte, not key array)
MOD_NONE   = 0x00
MOD_LCTRL  = 0x01
MOD_LSHIFT = 0x02
MOD_LALT   = 0x04
MOD_LGUI   = 0x08   # Command on iOS

# ---------------------------------------------------------------------------
# Globals
# ---------------------------------------------------------------------------
mainloop         = None
cpp_process      = None
connected        = False
hid_report_chrc  = None
hid_boot_chrc = None
dbus_bus         = None   # kept around so send_keystroke can emit signals
SOCKET_PATH      = "/tmp/hid_keyboard.sock"


# ===========================================================================
# Keystroke sender
# ===========================================================================

def _emit_report(report_bytes):
    """
    Update the characteristic value and emit a PropertiesChanged signal.
    """
    if hid_report_chrc is None:
        print("��� No HID Report characteristic")
        return
    
    value = dbus.Array(report_bytes, signature='y')
    hid_report_chrc.value = list(value)
    
    hid_report_chrc.notify_value()


def send_keystroke(keycode, modifier=MOD_NONE):
    """
    Push a single keystroke: key-down then key-up.
    Report format: [ReportID, Modifier, Reserved, Key1, Key2, Key3, Key4, Key5, Key6]
    """
    if hid_report_chrc is None:
        print("❌ No HID Report characteristic available")
        return False

    # Key DOWN
    _emit_report([0x01, modifier, 0x00, keycode, 0x00, 0x00, 0x00, 0x00, 0x00])
    time.sleep(0.2)
    # Key UP  (all zeros = nothing pressed)
    _emit_report([0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
    time.sleep(0.2)
    print(f"✅ Keystroke sent: keycode=0x{keycode:02x} modifier=0x{modifier:02x}")
    return True


# ===========================================================================
# Unix socket listener (background thread)
# ===========================================================================
def socket_listener():
    """
    Commands (newline-terminated):
        click                          → Enter key (generic "click" intent)
        press:<hex_keycode>            → single key, e.g. press:0x04  (a)
        press:<hex_keycode>:<hex_mod>  → key + modifier, e.g. press:0x04:0x02  (Shift+a)
        quit                           → shut down
    """
    if os.path.exists(SOCKET_PATH):
        os.unlink(SOCKET_PATH)

    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(SOCKET_PATH)
    os.chmod(SOCKET_PATH, 0o666)
    srv.listen(5)
    print(f"🔌 Listening for commands on {SOCKET_PATH}")

    while True:
        try:
            conn, _ = srv.accept()
        except Exception as e:
            print(f"⚠️  Socket accept error: {e}")
            break

        try:
            data = conn.recv(256).decode('utf-8').strip()
            conn.close()
            if not data:
                continue

            print(f"📨 Received command: '{data}'")

            if data == "quit":
                print("🛑 Quit command received")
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
            else:
                print(f"⚠️  Unknown command: '{data}'")

        except Exception as e:
            print(f"⚠️  Error handling command: {e}")

    srv.close()
    if os.path.exists(SOCKET_PATH):
        os.unlink(SOCKET_PATH)


# ===========================================================================
# BLE Advertisement
# ===========================================================================
class HIDAdvertisement(dbus.service.Object):
    PATH_BASE = '/org/bluez/hid/advertisement'

    def __init__(self, bus, index):
        self.path = self.PATH_BASE + str(index)
        self.bus  = bus
        self.service_uuids  = [HID_SERVICE_UUID]
        self.local_name     = "BBB-Keyboard-BLE"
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
            "Type":           "peripheral",
            "ServiceUUIDs":   dbus.Array(self.service_uuids, signature="s"),
            "LocalName":      self.local_name,
            "IncludeTxPower": self.include_tx_power
        }

    @dbus.service.method(ADVERTISING_IFACE)
    def Release(self):
        print("📢 Advertisement released")


# ===========================================================================
# GATT Application
# ===========================================================================
class Application(dbus.service.Object):
    PATH_BASE = '/org/bluez/hid/app'

    def __init__(self, bus):
        self.path     = self.PATH_BASE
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
# GATT Service
# ===========================================================================
class Service(dbus.service.Object):
    PATH_BASE = '/org/bluez/hid/service'

    def __init__(self, index, uuid, bus):
        self.path            = self.PATH_BASE + str(index)
        self.bus             = bus
        self.uuid            = uuid
        self.primary         = True
        self.characteristics = []
        dbus.service.Object.__init__(self, bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    def get_properties(self):
        return {
            GATT_SERVICE_IFACE: {
                "UUID":    self.uuid,
                "Primary": self.primary
            }
        }

    def add_characteristic(self, chrc):
        self.characteristics.append(chrc)


# ===========================================================================
# GATT Descriptor (CCCD)
# ===========================================================================
class Descriptor(dbus.service.Object):
    def __init__(self, uuid, flags, index, chrc, bus):
        self.path  = chrc.get_path() + "/desc" + str(index)
        self.bus   = bus
        self.uuid  = uuid
        self.flags = flags
        self.chrc  = chrc
        self.value = [0x00, 0x00]
        dbus.service.Object.__init__(self, bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    def get_properties(self):
        return {
            GATT_DESC_IFACE: {
                "UUID":           self.uuid,
                "Characteristic": self.chrc.get_path(),
                "Flags":          self.flags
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
        # If this is a CCCD write, toggle notifications on the parent characteristic.
        if self.uuid == CCCD_UUID:
            enabled = (len(self.value) >= 2 and self.value[0] == 0x01)
            if enabled:
                self.chrc.StartNotify()
            else:
                self.chrc.StopNotify()


class ReportReferenceDescriptor(Descriptor):
    def __init__(self, report_id, report_type, index, chrc, bus):
        # report_type: 0x01 = Input Report, 0x02 = Output Report, 0x03 = Feature Report
        super().__init__(REPORT_REFERENCE_UUID, ["read"], index, chrc, bus)
        self.value = [report_id, report_type]

# ===========================================================================
# GATT Characteristic
# ===========================================================================
class Characteristic(dbus.service.Object):
    def __init__(self, uuid, flags, index, service, bus):
        self.path        = service.get_path() + "/char" + str(index)
        self.bus         = bus
        self.uuid        = uuid
        self.flags       = flags
        self.service     = service
        self.value       = []
        self.notifying   = False
        self.descriptors = []
        dbus.service.Object.__init__(self, bus, self.path)

        # ✅ FIXED: UNCOMMENTED CCCD DESCRIPTOR CREATION
        '''if "notify" in flags or "indicate" in flags:
            cccd = Descriptor(CCCD_UUID, ["read", "write"], 0, self, bus)
            self.descriptors.append(cccd)'''

    def get_path(self):
        return dbus.ObjectPath(self.path)

    def get_properties(self):
        props = {
            GATT_CHRC_IFACE: {
                "UUID":    self.uuid,
                "Service": self.service.get_path(),
                "Flags":   self.flags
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
        print(f"DEBUG StartNotify uuid={self.uuid} flags={self.flags}")
        if self.notifying:
            return
        self.notifying = True
        print("🔔 Notification subscribed — CONNECTED!")
        on_ipad_connected()

    @dbus.service.method(GATT_CHRC_IFACE)
    def StopNotify(self):
        print(f"DEBUG StopNotify uuid={self.uuid}")
        if not self.notifying:
            return
        self.notifying = False
        print("🔕 Notification unsubscribed — DISCONNECTED")
        on_ipad_disconnected()

    def notify_value(self):
        print(f"DEBUG notify_value uuid={self.uuid} notifying={self.notifying} value={self.value}")
        self.PropertiesChanged(
            GATT_CHRC_IFACE,
            {'Value': dbus.Array(self.value, signature='y')},
            []
        )

    @dbus.service.signal(DBUS_PROP_IFACE, signature='sa{sv}as')
    def PropertiesChanged(self, interface, changed, invalidated):
        pass


# ===========================================================================
# HID Characteristics
# ===========================================================================
class HIDInformationCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_INFORMATION_UUID, ["read"], index, service, bus)
        self.value = [0x01, 0x01, 0x00, 0x00]

'''class HIDProtocolModeCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_PROTOCOL_MODE_UUID, ["read", "write-without-response"], index, service, bus)
        # 1 = Report Protocol, 0 = Boot Protocol
        self.value = [0x01]'''

class HIDProtocolModeCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_PROTOCOL_MODE_UUID, ["read", "write-without-response"], index, service, bus)
        self.value = [0x01]  # 1 = Report Protocol (not Boot Protocol)



class HIDBootKeyboardInputCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_BOOT_KEYBOARD_INPUT_UUID, ["read", "notify"], index, service, bus)
        self.value = [0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]  # 8-byte boot report


'''class HIDReportMapCharacteristic(Characteristic):
   def __init__(self, index, service, bus):
        super().__init__(HID_REPORT_MAP_UUID, ["read"], index, service, bus)
        # Standard HID Keyboard Report Descriptor (Apple-compatible)
        self.value = [
            0x05, 0x01,        # Usage Page (Generic Desktop)
            0x09, 0x06,        # Usage (Keyboard)
            0xA1, 0x01,        # Collection (Application)
            0x85, 0x01,        # Report ID (1)
            0x05, 0x07,        # Usage Page (Keyboard/Keypad)
            0x19, 0xE0,        # Usage Minimum (Left Control)
            0x29, 0xE7,        # Usage Maximum (Right GUI)
            0x15, 0x00,        # Logical Minimum (0)
            0x25, 0x01,        # Logical Maximum (1)
            0x75, 0x01,        # Report Size (1 bit)
            0x95, 0x08,        # Report Count (8)
            0x81, 0x02,        # Input (Data,Var,Abs)
            0x95, 0x01,        # Report Count (1)
            0x75, 0x08,        # Report Size (8 bits)
            0x81, 0x01,        # Input (Const,Arr,Abs)
            0x95, 0x06,        # Report Count (6)
            0x75, 0x08,        # Report Size (8 bits)
            0x15, 0x00,        # Logical Minimum (0)
            0x25, 0xE7,        # Logical Maximum (231) - FIXED
            0x05, 0x07,        # Usage Page (Keyboard)
            0x19, 0x04,        # Usage Minimum (0)
            0x29, 0xE7,        # Usage Maximum (231) - FIXED
            0x81, 0x00,        # Input (Data,Arr,Abs)
            0xC0,              # End Collection
        ]'''
class HIDReportMapCharacteristic(Characteristic):
   def __init__(self, index, service, bus):
        super().__init__(HID_REPORT_MAP_UUID, ["read"], index, service, bus)
        # Standard HID Keyboard Report Descriptor (Apple-compatible with Output Report)
        self.value = [
            0x05, 0x01,        # Usage Page (Generic Desktop)
            0x09, 0x06,        # Usage (Keyboard)
            0xA1, 0x01,        # Collection (Application)
            0x85, 0x01,        # Report ID (1) - Input Report
            0x05, 0x07,        # Usage Page (Keyboard/Keypad)
            0x19, 0xE0,        # Usage Minimum (Left Control)
            0x29, 0xE7,        # Usage Maximum (Right GUI)
            0x15, 0x00,        # Logical Minimum (0)
            0x25, 0x01,        # Logical Maximum (1)
            0x75, 0x01,        # Report Size (1 bit)
            0x95, 0x08,        # Report Count (8)
            0x81, 0x02,        # Input (Data,Var,Abs)
            0x95, 0x01,        # Report Count (1)
            0x75, 0x08,        # Report Size (8 bits)
            0x81, 0x01,        # Input (Const,Arr,Abs)
            0x95, 0x06,        # Report Count (6)
            0x75, 0x08,        # Report Size (8 bits)
            0x15, 0x00,        # Logical Minimum (0)
            0x25, 0xE7,        # Logical Maximum (231)
            0x05, 0x07,        # Usage Page (Keyboard)
            0x19, 0x00,        # Usage Minimum (0)
            0x29, 0xA4,        # Usage Maximum (231)
            0x81, 0x00,        # Input (Data,Arr,Abs)
            0x85, 0x02,        # Report ID (2) - Output Report
            0x95, 0x05,        # Report Count (5)
            0x75, 0x01,        # Report Size (1 bit)
            0x15, 0x00,        # Logical Minimum (0)
            0x25, 0x01,        # Logical Maximum (1)
            0x05, 0x08,        # Usage Page (LEDs)
            0x19, 0x01,        # Usage Minimum (Num Lock)
            0x29, 0x05,        # Usage Maximum (Kana)
            0x91, 0x02,        # Output (Data,Var,Abs)
            0x95, 0x01,        # Report Count (1)
            0x75, 0x03,        # Report Size (3 bits)
            0x91, 0x01,        # Output (Const,Array,Abs)
            0xC0,              # End Collection
        ]



class HIDControlPointCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_CONTROL_POINT_UUID,
                         ["write-without-response"], index, service, bus)


class HIDReportCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_REPORT_UUID,
                         ["read", "notify"], index, service, bus)
        self.value = [0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
        # ✅ FIXED: ADDED REPORT REFERENCE DESCRIPTOR
        self.descriptors.append(ReportReferenceDescriptor(0x01, 0x01, 1, self, bus))

class HIDOutputReportCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_REPORT_UUID,
                         ["read", "write-without-response"], index, service, bus)
        self.value = [0x02, 0x00]  # Report ID 2, LED status
        # Output Report Reference: [Report ID 2, Output type]
        self.descriptors.append(Descriptor(CCCD_UUID, ["read", "write"], 0, self, bus))
        self.descriptors.append(ReportReferenceDescriptor(0x01, 0x01, 1, self, bus))

class BatteryLevelCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(BATTERY_LEVEL_UUID,
                         ["read", "notify"], index, service, bus)
        self.value = [100]
        # Report Reference: [Report ID, Report Type]


# ===========================================================================
# Connection handlers
# ===========================================================================
def on_ipad_connected():
    global cpp_process, connected
    if connected:
        return
    connected = True
    print("\n" + "=" * 60)
    print("✅  iPhone CONNECTED to BLE HID keyboard!")
    print("=" * 60)

    if len(sys.argv) > 1:
        cpp_executable = sys.argv[1]
        print(f"🚀  Starting C++ program: {cpp_executable}")
        try:
            cpp_process = subprocess.Popen(
                [cpp_executable],
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True
            )
            print(f"✅  C++ program started (PID: {cpp_process.pid})")
        except Exception as e:
            print(f"❌  Failed to start C++ program: {e}")
    else:
        print("ℹ️   No C++ program specified (pass path as first argument)")
    print("=" * 60 + "\n")


def on_ipad_disconnected():
    global cpp_process, connected
    connected = False
    print("\n⚠️  iPhone disconnected")
    if cpp_process and cpp_process.poll() is None:
        print("🛑 Stopping C++ program…")
        cpp_process.terminate()
        try:
            cpp_process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            cpp_process.kill()
        cpp_process = None
        print("✅ C++ program stopped\n")


def signal_handler(sig, frame):
    print("\n\n🛑 Shutting down…")
    if cpp_process and cpp_process.poll() is None:
        cpp_process.terminate()
    if os.path.exists(SOCKET_PATH):
        os.unlink(SOCKET_PATH)
    if mainloop:
        mainloop.quit()
    sys.exit(0)


# ===========================================================================
# Main
# ===========================================================================
def main():
    global mainloop, hid_report_chrc, dbus_bus

    signal.signal(signal.SIGINT, signal_handler)

    print("=" * 60)
    print("🎹  BLE HID Keyboard for iPhone")
    print("=" * 60)
    print("Device Name : BBB-Keyboard")
    print("Service     : HID (Human Interface Device)")
    print("=" * 60 + "\n")

    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    dbus_bus = bus

    # Find adapter
    om = dbus.Interface(
        bus.get_object(BLUEZ_SERVICE_NAME, "/"),
        DBUS_OM_IFACE
    )
    objects = om.GetManagedObjects()

    adapter_path = None
    for path, ifaces in objects.items():
        if GATT_MANAGER_IFACE in ifaces and LE_ADVERTISING_MANAGER_IFACE in ifaces:
            adapter_path = path
            break

    if not adapter_path:
        print("❌  No Bluetooth adapter with GATT + LEAdvertising support found.")
        return

    print(f"📡  Using adapter: {adapter_path}")

    # Power on
    adapter_props = dbus.Interface(
        bus.get_object(BLUEZ_SERVICE_NAME, adapter_path),
        DBUS_PROP_IFACE
    )
    adapter_props.Set(ADAPTER_IFACE, "Powered",      dbus.Boolean(True,  variant_level=1))
    adapter_props.Set(ADAPTER_IFACE, "Discoverable", dbus.Boolean(True,  variant_level=1))
    print("✅  Adapter powered on and set discoverable")

    print("🔐  Setting up pairing agent...")
    try:
        adapter_props.Set(ADAPTER_IFACE, "Pairable", dbus.Boolean(True, variant_level=1))
        adapter_props.Set(ADAPTER_IFACE, "PairableTimeout", dbus.UInt32(0, variant_level=1))
        print("✅  Adapter set to pairable (no timeout)")
    except Exception as e:
        print(f"⚠️  Could not set pairable: {e}")

    # Build GATT app
    app = Application(bus)

    hid_svc = Service(0, HID_SERVICE_UUID, bus)
    hid_svc.add_characteristic(HIDInformationCharacteristic  (0, hid_svc, bus))
    hid_svc.add_characteristic(HIDReportMapCharacteristic    (1, hid_svc, bus))
    hid_svc.add_characteristic(HIDProtocolModeCharacteristic (2, hid_svc, bus))
    hid_svc.add_characteristic(HIDBootKeyboardInputCharacteristic (3, hid_svc, bus))

    report_chrc = HIDReportCharacteristic(4, hid_svc, bus)
    hid_svc.add_characteristic(report_chrc)
    hid_report_chrc = report_chrc   # global reference for send_keystroke()

    hid_svc.add_characteristic(HIDOutputReportCharacteristic(5, hid_svc, bus))
    hid_svc.add_characteristic(HIDControlPointCharacteristic (6, hid_svc, bus))
    
    app.add_service(hid_svc)

    bat_svc = Service(1, BATTERY_SERVICE_UUID, bus)
    bat_svc.add_characteristic(BatteryLevelCharacteristic(0, bat_svc, bus))
    app.add_service(bat_svc)

    # Register GATT
    gatt_manager = dbus.Interface(
        bus.get_object(BLUEZ_SERVICE_NAME, adapter_path),
        GATT_MANAGER_IFACE
    )
    print("🔄  Registering GATT services…")

    def on_app_registered():
        print("✅  GATT services registered")
    def on_app_error(error):
        print(f"❌  GATT registration failed: {error}")
        mainloop.quit()

    gatt_manager.RegisterApplication(
        app.get_path(), {},
        reply_handler=on_app_registered,
        error_handler=on_app_error
    )

    # Register Advertisement
    ad_manager = dbus.Interface(
        bus.get_object(BLUEZ_SERVICE_NAME, adapter_path),
        LE_ADVERTISING_MANAGER_IFACE
    )
    print("🔄  Registering BLE advertisement…")
    advertisement = HIDAdvertisement(bus, 0)

    def on_ad_registered():
        print("✅  Advertisement registered — BlueZ is now advertising")
        print()
        print("=" * 60)
        print("🎉  BLE HID Keyboard is ADVERTISING!")
        print("=" * 60)
        print("📱  Connect your iPhone via nRF Connect or Settings > Bluetooth")
        print()
        print("🔌  To send a test keystroke (from a second terminal):")
        print(f'     echo "click"      | nc -U {SOCKET_PATH}')
        print(f'     echo "press:0x04" | nc -U {SOCKET_PATH}   # types "a"')
        print("=" * 60)
        print("⏳  Waiting for connection…\n")

    def on_ad_error(error):
        print(f"❌  Advertisement registration failed: {error}")
        mainloop.quit()

    ad_manager.RegisterAdvertisement(
        advertisement.get_path(), {},
        reply_handler=on_ad_registered,
        error_handler=on_ad_error
    )

    # Start socket listener
    sock_thread = threading.Thread(target=socket_listener, daemon=True)
    sock_thread.start()

    # Main loop
    mainloop = GLib.MainLoop()
    try:
        mainloop.run()
    except KeyboardInterrupt:
        signal_handler(None, None)


if __name__ == "__main__":
    main()
