#!/usr/bin/env python3
"""
BLE HID Keyboard Advertiser for iOS — FIXED
============================================
Changes from original:
  1. All UUIDs expanded to full 128-bit form (BlueZ dbus requires this).
  2. Adapter is powered on and set discoverable via dbus BEFORE registering.
  3. Removed broken raw-HCI hcitool advertising commands (BlueZ handles this
     once the advertisement is registered; issuing raw HCI commands on top
     fights BlueZ and can disable advertising).
  4. Added CCCD (Client Characteristic Configuration Descriptor) to every
     characteristic that has the "notify" flag.  iOS/iPadOS will NOT subscribe
     to notifications without a CCCD object — this is the most common reason
     the device appears to connect but never actually works.
  5. Script must be run with "sudo".
  6. bluetoothd must be started with --experimental (see PRE-FLIGHT section
     below and the README comment at the top).
"""

# ---------------------------------------------------------------------------
# PRE-FLIGHT — run these commands on the BBB BEFORE running this script:
#
#   # 1) Make sure bluetoothd is in experimental mode:
#   sudo sed -i 's|ExecStart=.*|ExecStart=/usr/lib/bluetooth/bluetoothd -E|' \
#       /lib/systemd/system/bluetooth.service
#   sudo systemctl daemon-reload
#   sudo systemctl restart bluetooth
#   sudo systemctl status bluetooth          # confirm "active (running)"
#
#   # 2) Verify the adapter exists:
#   hciconfig                                # should show hci0 UP RUNNING
#   # If it shows "DOWN", run:
#   sudo hciconfig hci0 up
#
#   # 3) Run this script as root:
#   sudo python3 ble_hid_keyboard.py
# ---------------------------------------------------------------------------

import dbus
import dbus.service
import dbus.mainloop.glib
from gi.repository import GLib
import subprocess
import sys
import signal

# ---------------------------------------------------------------------------
# D-Bus / BlueZ interface constants
# ---------------------------------------------------------------------------
BLUEZ_SERVICE_NAME          = 'org.bluez'
GATT_MANAGER_IFACE          = 'org.bluez.GattManager1'
LE_ADVERTISING_MANAGER_IFACE= 'org.bluez.LEAdvertisingManager1'
ADAPTER_IFACE               = 'org.bluez.Adapter1'           # <-- NEW
DBUS_OM_IFACE               = 'org.freedesktop.DBus.ObjectManager'
DBUS_PROP_IFACE             = 'org.freedesktop.DBus.Properties'
GATT_SERVICE_IFACE          = 'org.bluez.GattService1'
GATT_CHRC_IFACE             = 'org.bluez.GattCharacteristic1'
GATT_DESC_IFACE             = 'org.bluez.GattDescriptor1'    # <-- NEW (for CCCD)
ADVERTISING_IFACE           = 'org.bluez.LEAdvertisement1'

# ---------------------------------------------------------------------------
# Full 128-bit UUIDs  (BlueZ dbus requires the long form)
# ---------------------------------------------------------------------------
def full_uuid(short):
    """Expand a 4-char short UUID to the standard 128-bit BLE base form."""
    return f"0000{short}-0000-1000-8000-00805f9b34fb"

HID_SERVICE_UUID            = full_uuid("1812")
BATTERY_SERVICE_UUID        = full_uuid("180f")
DEVICE_INFO_SERVICE_UUID    = full_uuid("180a")

HID_INFORMATION_UUID        = full_uuid("2a4a")
HID_REPORT_MAP_UUID         = full_uuid("2a4b")
HID_CONTROL_POINT_UUID      = full_uuid("2a4c")
HID_REPORT_UUID             = full_uuid("2a4d")
BATTERY_LEVEL_UUID          = full_uuid("2a19")
CCCD_UUID                   = full_uuid("2902")   # Client Characteristic Configuration Descriptor

# ---------------------------------------------------------------------------
# Globals
# ---------------------------------------------------------------------------
mainloop    = None
cpp_process = None
connected   = False

# ===========================================================================
# BLE Advertisement
# ===========================================================================
class HIDAdvertisement(dbus.service.Object):
    PATH_BASE = '/org/bluez/hid/advertisement'

    def __init__(self, bus, index):
        self.path = self.PATH_BASE + str(index)
        self.bus  = bus
        self.service_uuids  = [HID_SERVICE_UUID]   # full UUID now
        self.local_name     = "BBB-Keyboard"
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
                # Include any descriptors (e.g. CCCDs) attached to the chrc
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
# GATT Descriptor  (new — needed for CCCD)
# ===========================================================================
class Descriptor(dbus.service.Object):
    def __init__(self, uuid, flags, index, chrc, bus):
        self.path  = chrc.get_path() + "/desc" + str(index)
        self.bus   = bus
        self.uuid  = uuid
        self.flags = flags
        self.chrc  = chrc
        self.value = [0x00, 0x00]   # default: notifications disabled
        dbus.service.Object.__init__(self, bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    def get_properties(self):
        return {
            GATT_DESC_IFACE: {
                "UUID":      self.uuid,
                "Characteristic": self.chrc.get_path(),
                "Flags":     self.flags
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
        self.descriptors = []                          # <-- NEW
        dbus.service.Object.__init__(self, bus, self.path)

        # Auto-add a CCCD if this characteristic supports notify or indicate
        if "notify" in flags or "indicate" in flags:
            cccd = Descriptor(CCCD_UUID, ["read", "write"], 0, self, bus)
            self.descriptors.append(cccd)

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
        # Expose descriptors in the properties if needed by BlueZ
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
        print("🔔 Notification subscribed — CONNECTED!")
        on_ipad_connected()

    @dbus.service.method(GATT_CHRC_IFACE)
    def StopNotify(self):
        if not self.notifying:
            return
        self.notifying = False
        print("🔕 Notification unsubscribed — DISCONNECTED")
        on_ipad_disconnected()


# ===========================================================================
# HID-Specific Characteristics
# ===========================================================================
class HIDInformationCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_INFORMATION_UUID, ["read"], index, service, bus)
        # bcdHID=1.11, bCountryCode=0, Flags=RemoteWake|NormallyConnectable
        self.value = [0x11, 0x01, 0x00, 0x03]


class HIDReportMapCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_REPORT_MAP_UUID, ["read"], index, service, bus)
        # Standard USB HID Report Descriptor for a keyboard
        self.value = [
            0x05, 0x01,        # Usage Page (Generic Desktop)
            0x09, 0x06,        # Usage (Keyboard)
            0xA1, 0x01,        # Collection (Application)
            0x85, 0x01,        #   Report ID (1)
            # --- Modifier keys (8 bits) ---
            0x05, 0x07,        #   Usage Page (Key Codes)
            0x19, 0xE0,        #   Usage Minimum (224 — Left Ctrl)
            0x29, 0xE7,        #   Usage Maximum (231 — Right GUI)
            0x15, 0x00,        #   Logical Minimum (0)
            0x25, 0x01,        #   Logical Maximum (1)
            0x75, 0x01,        #   Report Size (1 bit)
            0x95, 0x08,        #   Report Count (8)
            0x81, 0x02,        #   Input (Data, Variable, Absolute)
            # --- Reserved byte ---
            0x95, 0x01,        #   Report Count (1)
            0x75, 0x08,        #   Report Size (8 bits)
            0x81, 0x01,        #   Input (Constant)
            # --- Key array (6 simultaneous keys) ---
            0x95, 0x06,        #   Report Count (6)
            0x75, 0x08,        #   Report Size (8 bits)
            0x15, 0x00,        #   Logical Minimum (0)
            0x25, 0x65,        #   Logical Maximum (101)
            0x05, 0x07,        #   Usage Page (Key Codes)
            0x19, 0x00,        #   Usage Minimum (0)
            0x29, 0x65,        #   Usage Maximum (101)
            0x81, 0x00,        #   Input (Data, Array)
            0xC0,              # End Collection
        ]


class HIDControlPointCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(HID_CONTROL_POINT_UUID,
                         ["write-without-response"], index, service, bus)


class HIDReportCharacteristic(Characteristic):
    """HID Input Report — carries keystrokes to the host.
    Format: [ReportID, Modifier, Reserved, Key1, Key2, Key3, Key4, Key5, Key6]
    """
    def __init__(self, index, service, bus):
        super().__init__(HID_REPORT_UUID,
                         ["read", "notify", "write"], index, service, bus)
        self.value = [0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]


class BatteryLevelCharacteristic(Characteristic):
    def __init__(self, index, service, bus):
        super().__init__(BATTERY_LEVEL_UUID,
                         ["read", "notify"], index, service, bus)
        self.value = [100]   # report 100 %


# ===========================================================================
# Connection / lifecycle helpers
# ===========================================================================
def on_ipad_connected():
    global cpp_process, connected
    if connected:
        return
    connected = True
    print("\n" + "=" * 60)
    print("✅  iPad CONNECTED to BLE HID keyboard!")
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
    print("\n⚠️   iPad disconnected")
    if cpp_process and cpp_process.poll() is None:
        print("🛑  Stopping C++ program…")
        cpp_process.terminate()
        try:
            cpp_process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            cpp_process.kill()
        cpp_process = None
        print("✅  C++ program stopped\n")


def signal_handler(sig, frame):
    print("\n\n🛑  Shutting down…")
    if cpp_process and cpp_process.poll() is None:
        cpp_process.terminate()
    if mainloop:
        mainloop.quit()
    sys.exit(0)


# ===========================================================================
# Main
# ===========================================================================
def main():
    global mainloop

    signal.signal(signal.SIGINT, signal_handler)

    print("=" * 60)
    print("🎹  BLE HID Keyboard for iPad")
    print("=" * 60)
    print("Device Name : BBB-Keyboard")
    print("Service     : HID (Human Interface Device)")
    print("=" * 60 + "\n")

    # --- D-Bus setup --------------------------------------------------------
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()

    # --- Find the adapter (need both GattManager1 AND LEAdvertisingManager1) --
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
        print("    • Is bluetoothd running?   sudo systemctl status bluetooth")
        print("    • Is it in experimental mode (-E)?")
        print("    • Is the adapter up?       sudo hciconfig hci0 up")
        return

    print(f"📡  Using adapter: {adapter_path}")

    # --- Power on the adapter & set discoverable (CRITICAL) -----------------
    adapter_props = dbus.Interface(
        bus.get_object(BLUEZ_SERVICE_NAME, adapter_path),
        DBUS_PROP_IFACE
    )
    adapter_props.Set(ADAPTER_IFACE, "Powered",      dbus.Boolean(True,  variant_level=1))
    adapter_props.Set(ADAPTER_IFACE, "Discoverable", dbus.Boolean(True,  variant_level=1))
    print("✅  Adapter powered on and set discoverable")

    # --- Build GATT application ---------------------------------------------
    app = Application(bus)

    # HID Service
    hid_svc = Service(0, HID_SERVICE_UUID, bus)
    hid_svc.add_characteristic(HIDInformationCharacteristic  (0, hid_svc, bus))
    hid_svc.add_characteristic(HIDReportMapCharacteristic    (1, hid_svc, bus))
    hid_svc.add_characteristic(HIDReportCharacteristic       (2, hid_svc, bus))
    hid_svc.add_characteristic(HIDControlPointCharacteristic (3, hid_svc, bus))
    app.add_service(hid_svc)

    # Battery Service
    bat_svc = Service(1, BATTERY_SERVICE_UUID, bus)
    bat_svc.add_characteristic(BatteryLevelCharacteristic(0, bat_svc, bus))
    app.add_service(bat_svc)

    # --- Register GATT application ------------------------------------------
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

    # --- Register BLE Advertisement ----------------------------------------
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
        print("📱  On your iPad / iPhone:")
        print("     1. Open Settings ▸ Bluetooth")
        print("     2. Look for 'BBB-Keyboard' under 'Other Devices'")
        print("     3. Tap to connect")
        print()
        print("💡  Or use 'nRF Connect' to verify the advertisement.")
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

    # --- Run GLib main loop -------------------------------------------------
    mainloop = GLib.MainLoop()
    try:
        mainloop.run()
    except KeyboardInterrupt:
        signal_handler(None, None)


if __name__ == "__main__":
    main()