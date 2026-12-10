#!/usr/bin/env python3
import socket
import struct
import time
from datetime import datetime
from nptdms import TdmsWriter, TdmsFile, RootObject, GroupObject, ChannelObject
import numpy as np
import threading
import queue
import glob
import os

# BLE imports
import dbus
import dbus.exceptions
import dbus.mainloop.glib
import dbus.service
from gi.repository import GLib
import subprocess

# Global handle for spawned C++ interactive process
cpp_proc = None
CPP_PATH = "./test_i"   # update path here if your binary is elsewhere
CPP_ARGS = ["6384","131","6","0","2"]   # sens_acc, sens_gyr, amp_eog, amp_eeg, time_command
# Global settings server reference
settings_server = None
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

# Global queue for position data to send via BLE
position_queue = queue.Queue()
startSending = False

# Global TDMS server reference and file sender
tdms_server = None
file_sender = None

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
        print(f" ReadValue: {self.value}")
        return self.value

    @dbus.service.method(GATT_CHRC_IFACE,
                         in_signature="aya{sv}")
    def WriteValue(self, value, options):
        global startSending, cpp_proc, CPP_PATH, CPP_ARGS, file_sender
        data = "".join([chr(b) for b in value])
        print(f"️ WriteValue from app: {data}")

        # SEND_FILE -> start transmitting latest TDMS file
        if data == "SEND_FILE":
            print(" BLE SEND_FILE command received")
            if file_sender:
                file_sender.start_sending()
            return

        # simple BLE START/STOP for BLE notify behavior (keeps original)
        if data == "START":
            startSending = True
            print(" BLE START command received from app")
            return
        elif data in ["STOP", "STOP_IMP", "STOP_ARM"]:
            startSending = False
            if data == "STOP":
                print(" BLE STOP command received from app")
            elif data == "STOP_IMP":
                print ("STOPPING IMPEDANCE")
                startSending = False
                if file_sender:
                    file_sender.stop_sending()

                # Clear the position queue to prevent old impedance from being sent
                with position_queue.mutex:
                    position_queue.queue.clear()

                if cpp_proc and cpp_proc.poll() is None:
                    cpp_proc.stdin.write(b"3\n")
                    cpp_proc.stdin.flush()
                    print(f" Sent '3' to test_i (stop command for {data})")


            # Stop file sending if active
            if file_sender:
                file_sender.stop_sending()

            # Send "3" to stop or exit test_i
            if cpp_proc and cpp_proc.poll() is None:
                try:
                    cpp_proc.stdin.write(b"3\n")
                    cpp_proc.stdin.flush()
                    print(f" Sent '3' to test_i (stop command for {data})")
                except Exception as e:
                    print(f"⚠️ Failed to send {data} stop to test_i:", e)
            else:
                print("️ No active test_i process to stop")
            return

        # START_IMP -> send case 4 to test_i (impedance)
        if data == "START_IMP":
            print(" BLE START_IMP command received – launching/test_i -> impedance")
            if cpp_proc is None or cpp_proc.poll() is not None:
                cpp_proc = subprocess.Popen([CPP_PATH] + CPP_ARGS,
                                             stdin=subprocess.PIPE,
                                             stdout=subprocess.DEVNULL,
                                             stderr=subprocess.DEVNULL)
                print(" Started test_i process, PID:", cpp_proc.pid)
            # send '4' (case 4 in test_i)
            cpp_proc.stdin.write(b"4\n")
            cpp_proc.stdin.flush()
            print(" Sent '4' to test_i (impedance)")


        # START_ARM -> FIRST stop impedance, THEN send case 5
        if data == "START_ARM":
            print("💪 BLE START_ARM command received")
            
            # STEP 1: Stop sending impedance data
            
            startSending = False
            
            # Clear the position queue
            with position_queue.mutex:
                position_queue.queue.clear()
            
            print("   → Stopping impedance (waiting 1.5s for loop to exit)...")
            time.sleep(1.5)  # Give C++ time to exit impedance loop naturally
            print("   ✓ Ready to start arm setup")
            
            # STEP 2: Send case 5 to start arm setup
            if cpp_proc is None or cpp_proc.poll() is not None:
                try:
                    if not os.path.isfile(CPP_PATH):
                        print(f"❌ {CPP_PATH} not found")
                        return
                    cpp_proc = subprocess.Popen([CPP_PATH] + CPP_ARGS,
                                                 stdin=subprocess.PIPE,
                                                 stdout=subprocess.DEVNULL,
                                                 stderr=subprocess.DEVNULL)
                    print(f"✅ Started test_i, PID: {cpp_proc.pid}")
                except Exception as e:
                    print(f"❌ Failed to start test_i: {e}")
                    cpp_proc = None
                    return
            
            # Send case 5
            try:
                cpp_proc.stdin.write(b"5\n")
                cpp_proc.stdin.flush()
                print("✅ Sent '5' to test_i (Arm_setup)")
            except Exception as e:
                print(f"❌ Failed to send '5': {e}")
            return
        # SEND_SETTINGS -> receive settings from app and forward to C++
        if data.startswith("SEND_SETTINGS:"):
            settings_data = data.replace("SEND_SETTINGS:", "").strip()
            print(f"\n📥 BLE SEND_SETTINGS command received")
            print(f"   Settings length: {len(settings_data)} characters")
            
            # Create settings server and store data
            global settings_server
            settings_server = SettingsServer(port=65433)
            settings_server.set_settings(settings_data)
            
            # Start settings server in background thread
            def send_settings_thread():
                settings_server.send_to_cpp()
            
            settings_thread = threading.Thread(target=send_settings_thread, daemon=True)
            settings_thread.start()
            
            # Now trigger C++ to run case 8
            if cpp_proc is None or cpp_proc.poll() is not None:
                try:
                    if not os.path.isfile(CPP_PATH):
                        print(f"❌ {CPP_PATH} not found")
                        return
                    cpp_proc = subprocess.Popen([CPP_PATH] + CPP_ARGS,
                                                 stdin=subprocess.PIPE,
                                                 stdout=subprocess.PIPE,
                                                 stderr=subprocess.PIPE,
                                                 text=True,
                                                 bufsize=1)
                    print(f"✅ Started test_i, PID: {cpp_proc.pid}")
                    time.sleep(0.5)  # Give it time to initialize
                except Exception as e:
                    print(f"❌ Failed to start test_i: {e}")
                    cpp_proc = None
                    return
            
            # Send case 8 to trigger settings reception
            try:
                time.sleep(0.5)  # Wait for settings server to start
                cpp_proc.stdin.write("8\n")
                cpp_proc.stdin.flush()
                print("✅ Sent '8' to test_i (trigger settings reception)")
                
            except Exception as e:
                print(f"❌ Failed to send case 8: {e}")
            return
# If we get here, it's an unhandled write
        print(f"️ Unhandled BLE write: {data}")

    @dbus.service.method(GATT_CHRC_IFACE)
    def StartNotify(self):
        self.notifying = True
        print(f" Notifications enabled by app")

    @dbus.service.method(GATT_CHRC_IFACE)
    def StopNotify(self):
        self.notifying = False
        print(f" Notifications disabled by app")

    @dbus.service.signal(dbus.PROPERTIES_IFACE, signature="sa{sv}as")
    def PropertiesChanged(self, interface, changed, invalidated):
        pass

# ----------------- BLE Notification Loop -----------------
def chunk_string(s, n=20):
    return [s[i:i+n] for i in range(0, len(s), n)]
command_queue = queue.Queue()

def notify_loop(notify_char):
    while True:
        # Send position / live data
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
        
        # Send command messages (START_ARM, etc.)
        if notify_char.notifying:
            try:
                cmd_str = command_queue.get_nowait()
                val = [ord(c) for c in cmd_str]
                notify_char.value = val
                notify_char.PropertiesChanged(
                    GATT_CHRC_IFACE,
                    {"Value": dbus.Array(val, signature="y")},
                    []
                )
                print(f"📤 Sent command to app via BLE: {cmd_str}")
            except queue.Empty:
                pass
        
        time.sleep(0.05)



# ----------------- File Sender for TDMS Transmission -----------------
class FileSender:
    def __init__(self, notify_char):
        self.notify_char = notify_char
        self.is_sending = False
        self.send_thread = None
        
    def start_sending(self):
        """Start sending the most recent TDMS file"""
        if self.is_sending:
            print("️ Already sending a file")
            return
            
        # Find most recent TDMS file
        tdms_files = glob.glob("TRIAL_*.tdms")
        if not tdms_files:
            print("❌ No TDMS files found")
            return
            
        # Get most recent file
        latest_file = max(tdms_files, key=lambda f: os.path.getmtime(f))
        print(f"📁 Found latest TDMS file: {latest_file}")
        
        # Convert TDMS to CSV format in memory
        try:
            tdms_file = TdmsFile.read(latest_file)
            group = tdms_file['Alextest']
            
            # Extract channels
            eeg1 = group['EEG 1'][:]
            eeg2 = group['EEG 2'][:]
            eeg3 = group['EEG 3'][:]
            eeg4 = group['EEG 4'][:]
            eeg5 = group['EEG 5'][:]
            position = group['Position'][:]
            imagine = group['Imagine'][:]
            move = group['Move'][:]
            
            # Create lines in CSV format
            self.lines = []
            for i in range(len(eeg1)):
                line = f"{eeg1[i]:.9f},{eeg2[i]:.9f},{eeg3[i]:.9f},{eeg4[i]:.9f},{eeg5[i]:.9f},{position[i]:.2f},{int(imagine[i])},{int(move[i])}"
                self.lines.append(line)
            
            print(f" Loaded {len(self.lines)} samples from TDMS file")
            
            # Start sending thread
            self.is_sending = True
            self.send_thread = threading.Thread(target=self._send_loop, daemon=True)
            self.send_thread.start()
            
        except Exception as e:
            print(f" Failed to load TDMS file: {e}")
    
    def stop_sending(self):
        """Stop sending file"""
        self.is_sending = False
        if self.send_thread:
            self.send_thread.join(timeout=1.0)
        print(" File sending stopped")
    
    def _send_loop(self):
        """Send lines one by one via BLE notifications"""
        print(f" Starting file transmission ({len(self.lines)} lines)")
        
        for idx, line in enumerate(self.lines):
            if not self.is_sending:
                print("️ Transmission interrupted")
                break
                
            # Send via BLE notification
            val = [ord(c) for c in line]
            self.notify_char.value = val
            self.notify_char.PropertiesChanged(GATT_CHRC_IFACE,
                                              {"Value": dbus.Array(val, signature="y")},
                                              [])
            
            # Print progress every 250 lines (1 second worth)
            if (idx + 1) % 250 == 0:
                print(f" Sent {idx + 1}/{len(self.lines)} lines ({((idx+1)/len(self.lines)*100):.1f}%)")
            
            time.sleep(0.010)  # 10ms delay = ~100 lines/sec (mimics ESP32 timing)
        
        # Send EOF marker
        if self.is_sending:
            eof_val = [ord(c) for c in "EOF"]
            self.notify_char.value = eof_val
            self.notify_char.PropertiesChanged(GATT_CHRC_IFACE,
                                              {"Value": dbus.Array(eof_val, signature="y")},
                                              [])
            print(" File transmission complete (EOF sent)")
        
        self.is_sending = False
# ----------------- Settings TCP Server -----------------
class SettingsServer:
    def __init__(self, port=65433):
        self.port = port
        self.server_socket = None
        self.settings_data = ""
        
    def set_settings(self, settings_str):
        """Store settings to be sent to C++"""
        self.settings_data = settings_str
        print(f"📝 Settings stored: {settings_str[:100]}...")
    
    def send_to_cpp(self):
        """Send settings to C++ when it connects"""
        if not self.settings_data:
            print("⚠️ No settings data to send")
            return False
        
        try:
            # Create server socket
            self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server_socket.bind(('127.0.0.1', self.port))
            self.server_socket.listen(1)
            
            # Set timeout so we don't wait forever
            self.server_socket.settimeout(10.0)
            
            print(f"📡 Settings server listening on port {self.port}...")
            print("   Waiting for C++ to connect...")
            
            conn, addr = self.server_socket.accept()
            print(f"✅ C++ connected from {addr}")
            
            # Send settings
            message = self.settings_data + "\n"
            conn.send(message.encode('utf-8'))
            print(f"✅ Sent {len(message)} bytes to C++")
            
            # Close connection
            conn.close()
            self.server_socket.close()
            
            print("✅ Settings transmission complete")
            return True
            
        except socket.timeout:
            print("⏱️ Timeout waiting for C++ connection")
            if self.server_socket:
                self.server_socket.close()
            return False
        except Exception as e:
            print(f"❌ Settings server error: {e}")
            if self.server_socket:
                self.server_socket.close()
            return False
# ----------------- TDMS Data Server -----------------
class CalibrationDataServer:
    def __init__(self, port=65432):
        self.port = port
        
        # Track samples
        self.sample_counter = 0
        self.last_arm_position = 0.0
        
        # Recording control
        self.is_recording = False
        
        # For TDMS file
        self.tdms_file = None
        self.trial_number = 0
        
        # Data storage for current trial
        self.trial_data = {
            'EEG_1': [],
            'EEG_2': [],
            'EEG_3': [],
            'EEG_4': [],
            'EEG_5': [],
            'Position': [],
            'Imagine': [],
            'Move': []
        }
        
    def create_tdms_file(self):
        """Create TDMS file matching TRIAL_0 structure"""
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = f"TRIAL_{self.trial_number}_{timestamp}.tdms"
        self.tdms_file = filename
        
        print(f" Created TDMS file: {filename}")
        return filename
    
    def write_to_tdms(self):
        """Write collected data to TDMS file"""
        if not self.trial_data['Position']:
            print("️ No data to write")
            return
        
        # Create channel objects matching TRIAL_0 structure
        channels = []
        
        # EEG Channels 1-5 (DT_DOUBLE) - minimal properties
        for i in range(1, 6):
            channel = ChannelObject(
                "Alextest", 
                f"EEG {i}",
                np.array(self.trial_data[f'EEG_{i}'], dtype=np.float64),
                properties={
                    "Datatype": "DT_DOUBLE",
                    "NI_ArrayColumn": i - 1
                }
            )
            channels.append(channel)
        
        # Position Channel
        position_channel = ChannelObject(
            "Alextest",
            "Position",
            np.array(self.trial_data['Position'], dtype=np.float64),
            properties={
                "Datatype": "DT_DOUBLE",
                "NI_ArrayColumn": 5
            }
        )
        channels.append(position_channel)
        
        # Imagine Channel
        imagine_channel = ChannelObject(
            "Alextest",
            "Imagine",
            np.array(self.trial_data['Imagine'], dtype=np.float64),
            properties={
                "Datatype": "DT_DOUBLE",
                "NI_ArrayColumn": 6
            }
        )
        channels.append(imagine_channel)
        
        # Move Channel
        move_channel = ChannelObject(
            "Alextest",
            "Move",
            np.array(self.trial_data['Move'], dtype=np.float64),
            properties={
                "Datatype": "DT_DOUBLE",
                "NI_ArrayColumn": 7
            }
        )
        channels.append(move_channel)
        
        # Root and Group - minimal properties
        root = RootObject(properties={})
        group = GroupObject("Alextest", properties={})
        
        # Write to file
        with TdmsWriter(self.tdms_file) as writer:
            writer.write_segment([root, group] + channels)
        
        print(f" Written {len(self.trial_data['Position'])} samples to {self.tdms_file}")
        print(f"   - EEG samples: {len(self.trial_data['EEG_1'])}")
        print(f"   - Position samples: {len(self.trial_data['Position'])}")
        
        # Clear buffers for next trial
        for key in self.trial_data:
            self.trial_data[key].clear()
        
        self.sample_counter = 0
        self.trial_number += 1
    
    def process_incoming_message(self, message):
        """Process messages from C++ - either commands or data"""
        message = message.strip()
        
        # Check for control commands
        if message == "START_RECORDING":
            self.start_recording()
            return
        elif message == "STOP_RECORDING":
            self.stop_recording()
            return
        elif message.startswith("IMPEDANCE:"):
            self.process_impedance_data(message)
            return
        # Auto-detect impedance data (semicolon-separated)
        if ';' in message and message.count(';') == 7:  # 8 values = 7 semicolons
            self.process_impedance_data(message)
            return
        # Otherwise, treat as data (only if recording)
        if self.is_recording:
            # Check if it's full 8-column format or just position
            if ',' in message:
                self.process_full_data(message)
            else:
                self.process_position_data(message)
        elif message == "START_ARM":
            print("💪 Received START_ARM from C++ – triggering arm setup")
            # Queue the message instead of sending directly
            command_queue.put("START_ARM")




    
    def start_recording(self):
        """Start recording data to TDMS"""
        self.is_recording = True
        self.create_tdms_file()
        print("\n" + "=" * 60)
        print(" RECORDING STARTED")
        print("=" * 60)
    
    def stop_recording(self):
        """Stop recording and save TDMS file"""
        if self.is_recording:
            print("\n" + "=" * 60)
            print("️ RECORDING STOPPED")
            print("=" * 60)
            self.write_to_tdms()
            self.is_recording = False
    
    def process_impedance_data(self, data_str):
        """
        Process impedance data from C++ and send immediately over BLE in MTU-sized chunks.
        Format: "45.20;52.10;48.90;51.00;49.30;55.20;53.80;50.10"
        """
        try:
            if data_str.startswith("IMPEDANCE:"):
                data_str = data_str.replace("IMPEDANCE:", "").strip()

            impedances = data_str.strip().split(";")
            if len(impedances) != 8:
                print(f"⚠️ Expected 8 impedance values, got {len(impedances)}")
                return

            # Validate and format numbers
            clean_impedances = [f"{float(v):.2f}" for v in impedances]
            out_str = ";".join(clean_impedances)

            # Print to console (same as before)
            print(f"\r🧠 ", end="")
            for i, imp in enumerate(clean_impedances):
                label = f"EEG{i+1}" if i < 5 else f"EOG{i-4}"
                print(f"{label}:{imp}Ω ", end="")
            print(flush=True)

           # --- Send immediately via BLE (app expects one-line format) ---
            if hasattr(self, 'notify_char') and self.notify_char.notifying:
                # Convert floats to integers
                int_impedances = [str(int(float(v))) for v in impedances]
                out_str = ";".join(int_impedances)

                # Encode as bytes and send in one go
                val = [ord(c) for c in out_str]
                self.notify_char.value = val
                self.notify_char.PropertiesChanged(
                    GATT_CHRC_IFACE,
                    {"Value": dbus.Array(val, signature="y")},
                    []
                )

                print(f"\n📡 Sent impedance to app: {out_str}")
            else:
                # Not notifying — still queue it if you want fallback behavior
                position_queue.put(out_str)


        except Exception as e:
            print(f"\n⚠️ Impedance parse error: {e} | Received: '{data_str}'")


    
    def process_full_data(self, data_str):
        """
        Process full 8-column data from C++
        Format: "eeg1,eeg2,eeg3,eeg4,eeg5,position,imagine,move"
        """
        try:
            values = data_str.split(',')
            if len(values) != 8:
                print(f"️ Expected 8 values, got {len(values)}: {data_str}")
                return
            
            eeg1 = float(values[0])
            eeg2 = float(values[1])
            eeg3 = float(values[2])
            eeg4 = float(values[3])
            eeg5 = float(values[4])
            position = float(values[5])
            imagine = float(values[6])
            move = float(values[7])
            
            # Store directly (no interpolation needed - already at 250 Hz)
            self.trial_data['EEG_1'].append(eeg1)
            self.trial_data['EEG_2'].append(eeg2)
            self.trial_data['EEG_3'].append(eeg3)
            self.trial_data['EEG_4'].append(eeg4)
            self.trial_data['EEG_5'].append(eeg5)
            self.trial_data['Position'].append(position)
            self.trial_data['Imagine'].append(imagine)
            self.trial_data['Move'].append(move)
            
            self.sample_counter += 1
            
            # Send position to BLE queue
            position_queue.put(position)
            
            # Print progress every 250 samples (1 second at 250Hz)
            if self.sample_counter % 250 == 0:
                print(f" Collected {self.sample_counter} samples | EEG1: {eeg1:.6f} | Pos: {position:.2f}")
                
        except ValueError as e:
            print(f"️ Parse error: {e} | Received: '{data_str}'")
    
    def process_position_data(self, position_str):
        """
        Process position from C++ (50 Hz) and interpolate to 250 Hz
        """
        try:
            position = float(position_str.strip())
            self.last_arm_position = position
            
            # Store position 5 times (5:1 ratio for 250Hz:50Hz)
            for _ in range(5):
                self.trial_data['Position'].append(position)
                
                # Placeholder EEG data (all zeros for now)
                for i in range(1, 6):
                    self.trial_data[f'EEG_{i}'].append(0.0)
                
                # Placeholder flags (all zeros for now)
                self.trial_data['Imagine'].append(0.0)
                self.trial_data['Move'].append(0.0)
                
                self.sample_counter += 1
            
            # Send position to BLE queue
            position_queue.put(position)
            
            # Print progress every 50 samples (0.2 seconds at 250Hz)
            if self.sample_counter % 50 == 0:
                print(f" Collected {self.sample_counter} samples | Position: {position:.2f}")
            
        except ValueError as e:
            print(f" Parse error: {e} | Received: '{position_str}'")
    
    def start_server(self):
        """Start TCP server to receive data from C++"""
        
        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server_socket.bind(('127.0.0.1', self.port))
        server_socket.listen(1)
        
        print(f" TCP Server listening on port {self.port}...")
        print(" Waiting for C++ connection...")
        
        conn, addr = server_socket.accept()
        print(f" Connected to C++ client: {addr}")
        print(" Ready to receive data")
        print("   - Waiting for START_RECORDING command...")
        print("-" * 60)
        
        buffer = ""
        try:
            while True:
                data = conn.recv(1024).decode('utf-8')
                if not data:
                    print("\n️ Connection closed by C++")
                    break
                
                buffer += data
                
                # Process complete lines (ending with \n)
                while '\n' in buffer:
                    line, buffer = buffer.split('\n', 1)
                    if line.strip():  # Ignore empty lines
                        self.process_incoming_message(line)
                    
        except KeyboardInterrupt:
            print("\n Server stopping (Ctrl+C pressed)...")
        except Exception as e:
            print(f"\n Error: {e}")
        finally:
            # Write final data to TDMS if still recording
            if self.is_recording:
                print("\n" + "=" * 60)
                print(" Writing final data to TDMS file...")
                self.write_to_tdms()
            conn.close()
            server_socket.close()
            print(" TCP Server closed")

# ----------------- Main -----------------
def main():
    global tdms_server, file_sender
    
    print("=" * 60)
    print(" TDMS + BLE Data Collection Server")
    print("=" * 60)
    print(" TDMS format: Matches TRIAL_0 structure")
    print(" TCP listening on: localhost:65432")
    print(" BLE Service UUID:", SERVICE_UUID)
    print(" Supports: START/STOP recording + START_ARM control")
    print(" Channels: EEG 1-5, Position, Imagine, Move")
    print(" Supports: SEND_FILE to transmit TDMS data via BLE")
    print("=" * 60)
    print()
    
    # Initialize BLE
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()

    app = Application(bus)
    service = Service(0, SERVICE_UUID, bus)
    notify_char = Characteristic(NOTIFY_CHAR_UUID, ["notify"], 0, service, bus)
    write_char = Characteristic(WRITE_CHAR_UUID, ["write", "write-without-response"], 1, service, bus)

    service.add_characteristic(notify_char)
    service.add_characteristic(write_char)
    app.add_service(service)

    # Initialize file sender
    file_sender = FileSender(notify_char)

    # Start BLE notification loop
    ble_thread = threading.Thread(target=notify_loop, args=(notify_char,), daemon=True)
    ble_thread.start()

    # Register GATT service
    om = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, "/"), DBUS_OM_IFACE)
    objects = om.GetManagedObjects()
    adapter_path = None
    for path, ifaces in objects.items():
        if GATT_MANAGER_IFACE in ifaces:
            adapter_path = path
            break

    if not adapter_path:
        print("️ GATT Manager not found – run bluetoothd with -E flag")
        return

    service_manager = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, adapter_path), GATT_MANAGER_IFACE)
    ad_manager = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, adapter_path), LE_ADVERTISING_MANAGER_IFACE)
##
##    print(" Registering BLE GATT application...")
##    service_manager.RegisterApplication(app.get_path(), {},
##                                        reply_handler=lambda: print(" BLE GATT app registered"),
##                                        error_handler=lambda e: print(f" BLE registration failed: {e}"))
##
##    advertisement = Advertisement(bus, 0)
##    ad_manager.RegisterAdvertisement(advertisement.get_path(), {},
##                                     reply_handler=lambda: print(" BLE Advertisement registered"),
##                                     error_handler=lambda e: print(f" BLE Advertisement failed: {e}"))
    registration_ok = {"app": False, "ad": False}

    def _try_start_tdms_server():
        # start TDMS server only when both app and ad registered
        if registration_ok["app"] and registration_ok["ad"]:
            global tdms_server
            tdms_server = CalibrationDataServer(port=65432)
            tdms_server.notify_char = notify_char 
            tdms_thread = threading.Thread(target=tdms_server.start_server, daemon=True)
            tdms_thread.start()
            print(" ✅ TDMS TCP server started (post-BLE registration)")

    def on_register_app_success():
        print("🎉 BLE GATT app registered")
        registration_ok["app"] = True
        _try_start_tdms_server()

    def on_register_app_error(e):
        print("❌ BLE registration failed:", repr(e))

    def on_register_ad_success():
        print("🎉 BLE Advertisement registered")
        registration_ok["ad"] = True
        _try_start_tdms_server()

    def on_register_ad_error(e):
        print("❌ BLE Advertisement failed:", repr(e))

    print(" Registering BLE GATT application...")
    service_manager.RegisterApplication(app.get_path(), {},
                                        reply_handler=on_register_app_success,
                                        error_handler=on_register_app_error)

    advertisement = Advertisement(bus, 0)
    ad_manager.RegisterAdvertisement(advertisement.get_path(), {},
                                     reply_handler=on_register_ad_success,
                                     error_handler=on_register_ad_error)
    # Start TDMS server in separate thread
##    tdms_server = CalibrationDataServer(port=65432)
##    tdms_thread = threading.Thread(target=tdms_server.start_server, daemon=True)
##    tdms_thread.start()

    # Run GLib main loop for BLE
    print("\n Server running... (Ctrl+C to stop)")
    main_loop = GLib.MainLoop()
    try:
        main_loop.run()
    except KeyboardInterrupt:
        print("\n Shutting down...")

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        import traceback
        print("Fatal error in main():", repr(e))
        traceback.print_exc()
