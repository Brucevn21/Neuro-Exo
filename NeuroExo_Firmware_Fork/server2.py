#!/usr/bin/env python3
"""
Standalone test script to send START_ARM command to test_i via stdin,
monitor position data from the TCP server, and send it via BLE.
"""

import subprocess
import time
import socket
import threading
import sys
import queue

# BLE imports
import dbus
import dbus.exceptions
import dbus.mainloop.glib
import dbus.service
from gi.repository import GLib

# Configuration
CPP_PATH = "./test_i"
CPP_ARGS = ["6384", "131", "6", "0", "2"]
TCP_PORT = 65432

# BLE UUIDs
SERVICE_UUID     = "12345678-1234-1234-1234-123456789abc"
NOTIFY_CHAR_UUID = "abcd1234-5678-1234-5678-abcdef123456"
WRITE_CHAR_UUID  = "ef125678-1234-5678-1234-abcdef654321"

BLUEZ_SERVICE_NAME = 'org.bluez'
GATT_MANAGER_IFACE = 'org.bluez.GattManager1'
LE_ADVERTISING_MANAGER_IFACE = 'org.bluez.LEAdvertisingManager1'
DBUS_OM_IFACE = 'org.freedesktop.DBus.ObjectManager'
GATT_SERVICE_IFACE = 'org.bluez.GattService1'
GATT_CHRC_IFACE = 'org.bluez.GattCharacteristic1'
ADVERTISING_IFACE = 'org.bluez.LEAdvertisement1'

# Global flags
position_received = False
position_queue = queue.Queue()
startSending = False
cpp_proc = None


# ----------------- BLE Advertisement -----------------
class Advertisement(dbus.service.Object):
    PATH_BASE = '/org/bluez/example/advertisement'

    def __init__(self, bus, index):
        self.path = self.PATH_BASE + str(index)
        self.bus = bus
        self.service_uuids = [SERVICE_UUID]
        dbus.service.Object.__init__(self, bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    @dbus.service.method(dbus.PROPERTIES_IFACE,
                         in_signature="ss", out_signature="v")
    def Get(self, interface, prop):
        if interface != ADVERTISING_IFACE:
            raise dbus.exceptions.DBusException("Invalid interface")
        if prop == "Type":
            return "peripheral"
        if prop == "ServiceUUIDs":
            return dbus.Array(self.service_uuids, signature="s")
        return None

    @dbus.service.method(dbus.PROPERTIES_IFACE,
                         in_signature="s", out_signature="a{sv}")
    def GetAll(self, interface):
        if interface != ADVERTISING_IFACE:
            raise dbus.exceptions.DBusException("Invalid interface")
        return {"Type": "peripheral",
                "ServiceUUIDs": dbus.Array(self.service_uuids, signature="s")}

    @dbus.service.method(ADVERTISING_IFACE, in_signature="")
    def Release(self):
        print("📢 Advertisement released")


# ----------------- GATT Application -----------------
class Application(dbus.service.Object):
    PATH_BASE = '/org/bluez/example/app'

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
        return response


# ----------------- GATT Service -----------------
class Service(dbus.service.Object):
    PATH_BASE = '/org/bluez/example/service'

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
        return {GATT_SERVICE_IFACE: {"UUID": self.uuid, "Primary": self.primary}}

    def add_characteristic(self, chrc):
        self.characteristics.append(chrc)


# ----------------- GATT Characteristic -----------------
class Characteristic(dbus.service.Object):
    def __init__(self, uuid, flags, index, service, bus):
        self.path = service.get_path() + "/char" + str(index)
        self.bus = bus
        self.uuid = uuid
        self.flags = flags
        self.service = service
        self.value = []
        self.notifying = False
        dbus.service.Object.__init__(self, bus, self.path)

    def get_path(self):
        return dbus.ObjectPath(self.path)

    def get_properties(self):
        return {GATT_CHRC_IFACE: {"UUID": self.uuid,
                                   "Service": self.service.get_path(),
                                   "Flags": self.flags}}

    @dbus.service.method(GATT_CHRC_IFACE,
                         in_signature="a{sv}", out_signature="ay")
    def ReadValue(self, options):
        print(f"📖 ReadValue: {self.value}")
        return self.value

    @dbus.service.method(GATT_CHRC_IFACE,
                         in_signature="aya{sv}")
    def WriteValue(self, value, options):
        global startSending, cpp_proc
        data = "".join([chr(b) for b in value])
        print(f"✍️  WriteValue from app: {data}")

        if data == "START":
            startSending = True
            print("▶️  BLE START command - will send position data")
            return
        elif data == "STOP":
            startSending = False
            print("⏹️  BLE STOP command")
            return
        elif data == "START_ARM":
            print("💪 BLE START_ARM command received from app!")
            startSending = True
            
            # Send case 5 to test_i
            if cpp_proc and cpp_proc.poll() is None:
                try:
                    cpp_proc.stdin.write("5\n")
                    cpp_proc.stdin.flush()
                    print("✅ Sent '5' to test_i (Arm_setup)")
                except Exception as e:
                    print(f"❌ Failed to send '5': {e}")
            return
        elif data == "STOP_ARM":
            print("🛑 BLE STOP_ARM command received")
            startSending = False
            
            # Send case 3 to stop test_i
            if cpp_proc and cpp_proc.poll() is None:
                try:
                    cpp_proc.stdin.write("3\n")
                    cpp_proc.stdin.flush()
                    print("✅ Sent '3' to test_i (stop)")
                except Exception as e:
                    print(f"❌ Failed to send '3': {e}")
            return

        print(f"⚠️  Unhandled BLE write: {data}")

    @dbus.service.method(GATT_CHRC_IFACE)
    def StartNotify(self):
        self.notifying = True
        print(f"🔔 Notifications enabled by app")

    @dbus.service.method(GATT_CHRC_IFACE)
    def StopNotify(self):
        self.notifying = False
        print(f"🔕 Notifications disabled by app")

    @dbus.service.signal(dbus.PROPERTIES_IFACE, signature="sa{sv}as")
    def PropertiesChanged(self, interface, changed, invalidated):
        pass


# ----------------- BLE Notification Loop -----------------
def notify_loop(notify_char):
    while True:
        if startSending and notify_char.notifying:
            try:
                value_str = str(position_queue.get_nowait())
                val = [ord(c) for c in value_str]
                notify_char.value = val
                notify_char.PropertiesChanged(
                    GATT_CHRC_IFACE,
                    {"Value": dbus.Array(val, signature="y")},
                    []
                )
                print(f"📤 Sent to app via BLE: {value_str}")
            except queue.Empty:
                pass
        
        time.sleep(0.05)


def tcp_listener():
    """Listen for position data from C++ on port 65432"""
    global position_received
    
    server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server_socket.bind(('127.0.0.1', TCP_PORT))
    server_socket.listen(1)
    
    print(f"📡 TCP Server listening on port {TCP_PORT}...")
    print("   Waiting for C++ connection...")
    
    try:
        conn, addr = server_socket.accept()
        print(f"✅ Connected to C++ client: {addr}")
        print("📊 Receiving position data:\n")
        
        buffer = ""
        while True:
            data = conn.recv(1024).decode('utf-8')
            if not data:
                print("\n🔌 Connection closed by C++")
                break
            
            buffer += data
            
            # Process complete lines
            while '\n' in buffer:
                line, buffer = buffer.split('\n', 1)
                if line.strip():
                    position_received = True
                    try:
                        position = float(line.strip())
                        print(f"\r📍 Arm Position: {position:>8.2f}   ", end='', flush=True)
                        
                        # Add to queue for BLE transmission
                        position_queue.put(f"{position:.2f}")
                        
                    except ValueError:
                        print(f"\n⚠️  Received: {line}")
                    
    except KeyboardInterrupt:
        print("\n\n⏹️  Interrupted by user")
    except Exception as e:
        print(f"\n❌ Error: {e}")
    finally:
        conn.close()
        server_socket.close()
        print("\n🔌 TCP Server closed")


def main():
    global cpp_proc, startSending
    
    print("=" * 60)
    print("🧪 ARM SETUP TEST SCRIPT (with BLE)")
    print("=" * 60)
    print(f"CPP Binary: {CPP_PATH}")
    print(f"TCP Port: {TCP_PORT}")
    print(f"BLE Service UUID: {SERVICE_UUID}")
    print("=" * 60)
    print()
    
    # Initialize BLE
    print("🔵 Initializing BLE...")
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()

    app = Application(bus)
    service = Service(0, SERVICE_UUID, bus)
    notify_char = Characteristic(NOTIFY_CHAR_UUID, ["notify"], 0, service, bus)
    write_char = Characteristic(WRITE_CHAR_UUID, ["write", "write-without-response"], 1, service, bus)

    service.add_characteristic(notify_char)
    service.add_characteristic(write_char)
    app.add_service(service)

    # Start BLE notification loop in background
    ble_thread = threading.Thread(target=notify_loop, args=(notify_char,), daemon=True)
    ble_thread.start()
    print("✅ BLE notification loop started")

    # Register GATT service
    om = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, "/"), DBUS_OM_IFACE)
    objects = om.GetManagedObjects()
    adapter_path = None
    for path, ifaces in objects.items():
        if GATT_MANAGER_IFACE in ifaces:
            adapter_path = path
            break

    if not adapter_path:
        print("❌ GATT Manager not found – run bluetoothd with -E flag")
        sys.exit(1)

    service_manager = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, adapter_path), GATT_MANAGER_IFACE)
    ad_manager = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, adapter_path), LE_ADVERTISING_MANAGER_IFACE)

    print("🔵 Registering BLE GATT application...")
    service_manager.RegisterApplication(app.get_path(), {},
                                        reply_handler=lambda: print("🎉 BLE GATT app registered"),
                                        error_handler=lambda e: print(f"❌ BLE registration failed: {e}"))

    advertisement = Advertisement(bus, 0)
    ad_manager.RegisterAdvertisement(advertisement.get_path(), {},
                                     reply_handler=lambda: print("🎉 BLE Advertisement registered"),
                                     error_handler=lambda e: print(f"❌ BLE Advertisement failed: {e}"))
    
    time.sleep(1.0)  # Wait for BLE registration
    
    # Start TCP listener in background
    listener_thread = threading.Thread(target=tcp_listener, daemon=True)
    listener_thread.start()
    
    time.sleep(0.5)  # Give server time to start
    
    # Launch test_i process
    print("\n🚀 Starting test_i process...")
    try:
        cpp_proc = subprocess.Popen(
            [CPP_PATH] + CPP_ARGS,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1
        )
        print(f"✅ test_i started (PID: {cpp_proc.pid})")
    except Exception as e:
        print(f"❌ Failed to start test_i: {e}")
        sys.exit(1)
    
    time.sleep(1.0)  # Give test_i time to initialize
    
    print("\n" + "=" * 60)
    print("📱 READY FOR BLE COMMANDS")
    print("=" * 60)
    print("Send 'START_ARM' from your app to trigger arm setup")
    print("Position data will be sent via BLE notifications")
    print("Press Ctrl+C to stop")
    print("=" * 60)
    print()
    
    # Run GLib main loop for BLE
    main_loop = GLib.MainLoop()
    try:
        main_loop.run()
    except KeyboardInterrupt:
        print("\n\n⏹️  Stopping test...")
        
        # Send stop command (case 3)
        if cpp_proc and cpp_proc.poll() is None:
            try:
                cpp_proc.stdin.write("3\n")
                cpp_proc.stdin.flush()
                print("📤 Sent '3' to stop test_i")
            except:
                pass
            
            time.sleep(1.0)
            
            # Force kill if still running
            if cpp_proc.poll() is None:
                print("🔪 Force killing test_i...")
                cpp_proc.kill()
        
        print("\n" + "=" * 60)
        print("✅ Test complete")
        print("=" * 60)


if __name__ == "__main__":
    main()
