#!/usr/bin/env python3
import socket
import time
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
CPP_PATH = "./main"
CPP_ARGS = ["6384","131","6","0","2"]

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
command_queue = queue.Queue()
startSending = False

# Global references
file_sender = None
update_server = None
position_server = None

# Helper function to print C++ output
def print_cpp_output(proc, prefix="[C++]"):
    """Read and print stdout from C++ process"""
    try:
        for line in proc.stdout:
            print(f"{prefix} {line.rstrip()}")
    except Exception as e:
        print(f"⚠️ Error reading C++ output: {e}")

def print_cpp_errors(proc, prefix="[C++ ERR]"):
    """Read and print stderr from C++ process"""
    try:
        for line in proc.stderr:
            print(f"{prefix} {line.rstrip()}")
    except Exception as e:
        print(f"⚠️ Error reading C++ errors: {e}")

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

    @dbus.service.method(dbus.PROPERTIES_IFACE, in_signature="ss", out_signature="v")
    def Get(self, interface, prop):
        if interface != ADVERTISING_IFACE:
            raise dbus.exceptions.DBusException("Invalid interface")
        if prop == "Type":
            return "peripheral"
        if prop == "ServiceUUIDs":
            return dbus.Array(self.service_uuids, signature="s")
        return None

    @dbus.service.method(dbus.PROPERTIES_IFACE, in_signature="s", out_signature="a{sv}")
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

    @dbus.service.method(GATT_CHRC_IFACE, in_signature="a{sv}", out_signature="ay")
    def ReadValue(self, options):
        print(f"📖 ReadValue: {self.value}")
        return self.value

    @dbus.service.method(GATT_CHRC_IFACE, in_signature="aya{sv}")
    def WriteValue(self, value, options):
        global startSending, cpp_proc, CPP_PATH, CPP_ARGS, file_sender
        data = "".join([chr(b) for b in value])
        print(f"✍️ WriteValue from app: {data}")

        if data.startswith("SEND_SETTINGS:"):
            settings_data = data.replace("SEND_SETTINGS:", "").strip()
            print(f"\n🔥 BLE SEND_SETTINGS command received")
            print(f"   Settings length: {len(settings_data)} characters")
            
            global settings_server
            settings_server = SettingsServer(port=65433)
            settings_server.set_settings(settings_data)
            settings_thread = threading.Thread(
                target=settings_server.send_to_cpp, 
                daemon=True
            )
            settings_thread.start()

            time.sleep(0.3)


            if cpp_proc is None or cpp_proc.poll() is not None:
                cpp_proc = subprocess.Popen([CPP_PATH] + CPP_ARGS,
                                            stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE,
                                            stderr=subprocess.PIPE,
                                            text=True,
                                            bufsize=1)
                print(f"✅ Started test_i process, PID: {cpp_proc.pid}")

                # Start output reading threads
                threading.Thread(target=print_cpp_output, args=(cpp_proc,), daemon=True).start()
                threading.Thread(target=print_cpp_errors, args=(cpp_proc,), daemon=True).start()
                
                time.sleep(1)
            
            # Tell C++ to connect (case 1)
            try:
                cpp_proc.stdin.write("1\n")
                cpp_proc.stdin.flush()
                print("✅ Sent '1' to test_i (trigger settings reception)")
            except Exception as e:
                print(f"❌ Failed to send case 1: {e}")
            return

        # START_IMP -> send case 2 to test_i (impedance)
        if data == "START_IMP":
            print("🔥 BLE START_IMP command received — launching test_i -> impedance")
            if cpp_proc is None or cpp_proc.poll() is not None:
                cpp_proc = subprocess.Popen([CPP_PATH] + CPP_ARGS,
                                            stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE,
                                            stderr=subprocess.PIPE,
                                            text=True,
                                            bufsize=1)
                print(f"✅ Started test_i process, PID: {cpp_proc.pid}")

                # Start output reading threads
                threading.Thread(target=print_cpp_output, args=(cpp_proc,), daemon=True).start()
                threading.Thread(target=print_cpp_errors, args=(cpp_proc,), daemon=True).start()
                
                time.sleep(1)

            try:
                cpp_proc.stdin.write("2\n")
                cpp_proc.stdin.flush()
                print("✅ Sent '2' to test_i (impedance)")
            except Exception as e:
                print(f"❌ Error: {e}")
            return
            
        # Simple START/STOP for BLE notifications
        if data == "START":
            startSending = True
            print("▶️ BLE START command received from app")
            return
        elif data in ["STOP", "STOP_IMP", "STOP_ARM"]:
            startSending = False
            if data == "STOP":
                print("⏹️ BLE STOP command received from app")
            elif data == "STOP_IMP":
                print("🛑 STOPPING IMPEDANCE")
                if file_sender:
                    file_sender.stop_sending()
                with position_queue.mutex:
                    position_queue.queue.clear()
                if cpp_proc and cpp_proc.poll() is None:
                    cpp_proc.stdin.write("2\n")
                    cpp_proc.stdin.flush()
                    print(f"📤 Sent '3' to test_i (stop impedance)")

            # Stop file sending if active
            if file_sender:
                file_sender.stop_sending()

            # Send "3" to stop or exit test_i
            if cpp_proc and cpp_proc.poll() is None:
                try:
                    cpp_proc.stdin.write("3\n")
                    cpp_proc.stdin.flush()
                    print(f"📤 Sent '3' to test_i (stop command)")
                except Exception as e:
                    print(f"⚠️ Failed to send stop to test_i:", e)
            return

        # START_SEQUENCE -> Enable BLE streaming and send case 4
        if data == "START_SEQUENCE":
            print("💪 BLE START_SEQUENCE command received")
            
            # Enable BLE streaming for position data
            startSending = True
            
            # Clear any old position data
            with position_queue.mutex:
                position_queue.queue.clear()
            
            print("   ✓ BLE streaming enabled for arm position data")
            
            # Launch test_i if not running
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
                    
                    # Start output reading threads
                    threading.Thread(target=print_cpp_output, args=(cpp_proc,), daemon=True).start()
                    threading.Thread(target=print_cpp_errors, args=(cpp_proc,), daemon=True).start()
                    
                except Exception as e:
                    print(f"❌ Failed to start test_i: {e}")
                    cpp_proc = None
                    return
            
            # Send case 4 to trigger Arm_setup
            try:
                cpp_proc.stdin.write("4\n")
                cpp_proc.stdin.flush()
                print("✅ Sent '4' to test_i (START_SEQUENCE)")
            except Exception as e:
                print(f"❌ Failed to send '4': {e}")
            return

        # SEND_FILE -> start transmitting latest CSV file - CASE 5
        if data == "SEND_ALL_FILES":
            print("📂 BLE SEND_FILE command received")
            if file_sender:
                file_sender.send_all_trials()
            return

        # EMERGENCY_STOP -> send case 6 to test_i 
        if data == "EMERGENCY_STOP":
            print("🔥 EMERGENCY_STOP RECEIVED")
            
            # If C++ is already running, stop it
            if cpp_proc and cpp_proc.poll() is None:
                try:
                    cpp_proc.stdin.write("6\n")
                    cpp_proc.stdin.flush()
                    print("✅ Sent '6' to test_i (EMERGENCY_STOP)")
                    
                    # Wait for process to terminate
                    cpp_proc.wait(timeout=2.0)
                except Exception as e:
                    print(f"⚠️ Error stopping C++: {e}")
                    cpp_proc.kill()  # Force kill if needed
            
            # Reset for next run
            cpp_proc = None
            
            # Clear queues
            with position_queue.mutex:
                position_queue.queue.clear()
            with command_queue.mutex:
                command_queue.queue.clear()
            
            print("✅ System reset - ready for next run")
            return
                    
        # END_STAGE -> send case 7 to test_i 
        if data == "END_STAGE":
            print("🔥 END_STAGE RECEIVED")
            if cpp_proc is None or cpp_proc.poll() is not None:
                cpp_proc = subprocess.Popen([CPP_PATH] + CPP_ARGS,
                                            stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE,
                                            stderr=subprocess.PIPE,
                                            text=True,
                                            bufsize=1)
                print(f"✅ Started test_i process, PID: {cpp_proc.pid}")

                threading.Thread(target=print_cpp_output, args=(cpp_proc,), daemon=True).start()
                threading.Thread(target=print_cpp_errors, args=(cpp_proc,), daemon=True).start()
                time.sleep(1)

            try:
                cpp_proc.stdin.write("7\n")
                cpp_proc.stdin.flush()
                print("✅ Sent '7' to test_i")
            except Exception as e:
                print(f"❌ Error: {e}")
            return

        # TRAIN_SVM -> send case 8 to test_i 
        if data == "TRAIN_SVM":
            print("🔥 TRAIN_SVM RECEIVED")
            if cpp_proc is None or cpp_proc.poll() is not None:
                cpp_proc = subprocess.Popen([CPP_PATH] + CPP_ARGS,
                                            stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE,
                                            stderr=subprocess.PIPE,
                                            text=True,
                                            bufsize=1)
                print(f"✅ Started test_i process, PID: {cpp_proc.pid}")

                threading.Thread(target=print_cpp_output, args=(cpp_proc,), daemon=True).start()
                threading.Thread(target=print_cpp_errors, args=(cpp_proc,), daemon=True).start()
                time.sleep(1)

            try:
                cpp_proc.stdin.write("8\n")
                cpp_proc.stdin.flush()
                print("✅ Sent '8' to test_i")
            except Exception as e:
                print(f"❌ Error: {e}")
            return

        # DEBUG_EEG -> send case 9 to test_i 
        if data == "DEBUG_EEG":
            print("🔥 DEBUG_EEG RECEIVED")
            if cpp_proc is None or cpp_proc.poll() is not None:
                cpp_proc = subprocess.Popen([CPP_PATH] + CPP_ARGS,
                                            stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE,
                                            stderr=subprocess.PIPE,
                                            text=True,
                                            bufsize=1)
                print(f"✅ Started test_i process, PID: {cpp_proc.pid}")

                threading.Thread(target=print_cpp_output, args=(cpp_proc,), daemon=True).start()
                threading.Thread(target=print_cpp_errors, args=(cpp_proc,), daemon=True).start()
                time.sleep(1)

            try:
                cpp_proc.stdin.write("9\n")
                cpp_proc.stdin.flush()
                print("✅ Sent '9' to test_i")
            except Exception as e:
                print(f"❌ Error: {e}")
            return

        # DEBUG_ARM -> send case 0 to test_i 
        if data == "DEBUG_ARM":
            print("🔥 DEBUG_ARM RECEIVED")
            if cpp_proc is None or cpp_proc.poll() is not None:
                cpp_proc = subprocess.Popen([CPP_PATH] + CPP_ARGS,
                                            stdin=subprocess.PIPE,
                                            stdout=subprocess.PIPE,
                                            stderr=subprocess.PIPE,
                                            text=True,
                                            bufsize=1)
                print(f"✅ Started test_i process, PID: {cpp_proc.pid}")

                threading.Thread(target=print_cpp_output, args=(cpp_proc,), daemon=True).start()
                threading.Thread(target=print_cpp_errors, args=(cpp_proc,), daemon=True).start()
                time.sleep(1)

            try:
                cpp_proc.stdin.write("0\n")
                cpp_proc.stdin.flush()
                print("✅ Sent '0' to test_i")
            except Exception as e:
                print(f"❌ Error: {e}")
            return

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
                #print(f"📤 Sent to app via BLE: {value_str}")  #commented out to remove clutter
            except queue.Empty:
                pass
        
        # Send command messages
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

# ----------------- Test Command Server -----------------
def command_test_server(write_char):
    """Simple TCP server for testing - simulates BLE writes"""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('127.0.0.1', 65434))
    s.listen(5)
    print("🧪 Command test server listening on port 65434")
    while True:
        try:
            conn, _ = s.accept()
            cmd = conn.recv(1024).decode('utf-8').strip()
            print(f"🧪 Test command received: {cmd}")
            write_char.WriteValue([ord(c) for c in cmd], {})
            conn.close()
        except Exception as e:
            print(f"⚠️ Command server error: {e}")

# ----------------- File Sender for CSV Transmission -----------------
class FileSender:
    def __init__(self, notify_char):
        self.notify_char = notify_char
        self.is_sending = False
        self.send_thread = None
        self.csv_directory = "/home/debian/Desktop/subject/Block_07212021-16-55-25"
        self.max_chunk_size = 400  # BLE MTU is typically 512 bytes -> changed to 400
        
    def get_all_trials(self):
        """Get list of all available trial files"""
        csv_pattern = os.path.join(self.csv_directory, "Trial_*.csv")
        csv_files = glob.glob(csv_pattern)
        
        def extract_trial_num(filename):
            try:
                return int(os.path.basename(filename).replace("Trial_", "").replace(".csv", ""))
            except:
                return 0
        
        csv_files.sort(key=extract_trial_num)
        return csv_files

    def set_csv_directory(self, new_directory):
        """Update the CSV directory path"""
        self.csv_directory = new_directory
        print(f"📁 CSV directory updated to: {new_directory}")

    def start_sending(self, trial_number=None):
        """Start sending a specific trial or the latest one"""
        if self.is_sending:
            print("⚠️ Already sending a file")
            return
        
        csv_files = self.get_all_trials()
        
        if not csv_files:
            print(f"❌ No CSV trial files found in {self.csv_directory}")
            return
        
        if trial_number is not None:
            selected_file = None
            for f in csv_files:
                if f"Trial_{trial_number}.csv" in f:
                    selected_file = f
                    break
            
            if not selected_file:
                print(f"❌ Trial {trial_number} not found")
                return
        else:
            selected_file = csv_files[-1]
        
        print(f"\n{'='*60}")
        print(f"📂 Selected file: {selected_file}")
        print(f"{'='*60}\n")
        
        self._load_and_send_file(selected_file)
    
    def send_all_trials(self):
        """Send all trials sequentially"""
        if self.is_sending:
            print("⚠️ Already sending files")
            return
        
        csv_files = self.get_all_trials()
        
        if not csv_files:
            print(f"❌ No CSV trial files found")
            return
        
        print(f"\n{'='*60}")
        print(f"📦 Sending {len(csv_files)} trials")
        print(f"{'='*60}\n")
        
        self.is_sending = True
        self.send_thread = threading.Thread(
            target=self._send_all_files, 
            args=(csv_files,), 
            daemon=True
        )
        self.send_thread.start()

    def send_specific_file(self, file_path):
        """Send a specific file by its full path - called from C++ via TCP"""
        if self.is_sending:
            print("⚠️ Already sending a file")
            return False
        
        # Check if file exists
        if not os.path.isfile(file_path):
            print(f"❌ File not found: {file_path}")
            return False
        
        # Check if it's a CSV
        if not file_path.endswith('.csv'):
            print(f"❌ File must be a CSV: {file_path}")
            return False
        
        # Check if notifications are enabled
        if not self.notify_char.notifying:
            print("❌ BLE notifications not enabled - cannot send file")
            return False
        
        print(f"\n{'='*60}")
        print(f"📂 Sending specific file: {file_path}")
        print(f"{'='*60}\n")
        
        # Extract filename for marker
        filename = os.path.basename(file_path)
        file_name_no_ext = filename.replace('.csv', '')
        
        self.is_sending = True
        
        # Send START marker
        marker = f"START_FILE:{file_name_no_ext}"
        self._send_ble_message(marker)
        time.sleep(0.1)  # Give app time to process marker
        
        # Send file content
        success = self._load_and_send_file(file_path, show_progress=True)
        
        if success:
            # Send END marker
            end_marker = f"END_FILE:{file_name_no_ext}"
            self._send_ble_message(end_marker)
            time.sleep(0.05)
            # Send EOF marker
            self._send_ble_message("EOF")
            print("📬 EOF marker sent\n")
            print(f"✅ File {filename} sent successfully\n")
        else:
            print(f"❌ Failed to send {filename}\n")
        
        self.is_sending = False
        return success
    
    def _send_all_files(self, file_list):
        """Send multiple files sequentially"""
        # Check if notifications are enabled before starting
        if not self.notify_char.notifying:
            print("❌ BLE notifications not enabled - cannot send files")
            self.is_sending = False
            return
        
        for idx, file_path in enumerate(file_list):
            if not self.is_sending:
                print("⚠️ Transmission interrupted")
                break
            
            trial_num = self._extract_trial_number(file_path)
            print(f"\n📤 Sending trial {idx+1}/{len(file_list)}: Trial_{trial_num}")
            
            # Send START marker with trial number
            marker = f"START_TRIAL:{trial_num}"
            print(f"\n the marker is: {marker}")
            self._send_ble_message(marker)
            time.sleep(0.5)  # Give app time to process marker
            
            # Send file content
            success = self._load_and_send_file(file_path, show_progress=True)
            
            if not success:
                print(f"❌ Failed to send trial {trial_num}")
                break
            
            # Send END marker
            end_marker = f"END_TRIAL:{trial_num}"
            print(f"\n the end marker is: {end_marker}")
            self._send_ble_message(end_marker)
            time.sleep(0.1)
        
        # Send final EOF marker
        self._send_ble_message("EOF")
        print(f"\n✅ All {len(file_list)} trials sent successfully")
        print("📬 EOF marker sent\n")
        self.is_sending = False
    
    def _extract_trial_number(self, file_path):
        """Extract trial number from filename"""
        try:
            basename = os.path.basename(file_path)
            # Handle formats like "Trial_2_50_0_52.csv" or "Trial_5.csv" or "Optimal_Model_015_300_1_1_0_11111_80.csv"
            parts = basename.replace("Trial_", "").replace(".csv", "").split("_")
            return parts[0]  # Return first number as string
        except:
            return "unknown"
    
    def _load_and_send_file(self, file_path, show_progress=True):
        """Load and send a single CSV file - sends each row as CSV format with aggressive chunking"""
        if not self.notify_char.notifying:
            print("❌ BLE notifications not enabled")
            return False
        
        try:
            with open(file_path, 'r') as f:
                lines = f.readlines()
        
            if len(lines) < 2:
                print("❌ CSV file is empty or invalid")
                return False
        
            total_lines = len(lines) - 1  # Exclude header
            print(f"📊 Sending {total_lines} CSV rows...")
            
            # Send header first (CSV format: Section,Parameter,Value)
            header = lines[0].strip()
            success = self._send_ble_message_with_retry(f"HEADER:{header}")
            if not success:
                print("❌ Failed to send header")
                return False
            time.sleep(0.02)
            
            # Send each CSV row
            for idx, line in enumerate(lines[1:], 1):
                if not self.is_sending or not self.notify_char.notifying:
                    print("\n⚠️ Sending stopped")
                    return False
                
                line = line.strip()
                if not line:
                    continue
                
                # AGGRESSIVE CHUNKING: Chunk ANY line with quotes OR over 300 bytes
                # This ensures all array/vector data gets chunked properly
                if '"' in line and len(line) > 100:
                    if '"' in line:
                        print(f"📦 Row {idx}: Contains quotes (len={len(line)}), chunking...")
                    else:
                        print(f"📦 Row {idx}: Long line ({len(line)} bytes), chunking...")
                    success = self._send_large_line_chunked(line, idx)
                else:
                    success = self._send_ble_message_with_retry(line)
                
                if not success:
                    print(f"\n❌ Failed to send row {idx}")
                    return False
                
                # Progress updates
                if show_progress and idx % 10 == 0:
                    percentage = (idx / total_lines) * 100
                    print(f"   Progress: {idx}/{total_lines} ({percentage:.1f}%)")
                
                # Delay between messages for BLE reliability
                time.sleep(0.015)  # 15ms delay between messages
            
            if show_progress:
                print(f"   ✅ Complete: {total_lines}/{total_lines} (100%)")
            
            return True
            
        except Exception as e:
            print(f"❌ Failed to send file {file_path}: {e}")
            import traceback
            traceback.print_exc()
            return False

    def _send_large_line_chunked(self, line, line_num):
        """Send a large line in chunks with markers"""
        # Use smaller chunk size for safety (400 bytes instead of 512)
        chunk_size = 400
        chunks = [line[i:i+chunk_size] for i in range(0, len(line), chunk_size)]
        total_chunks = len(chunks)
        
        print(f"   📦 Splitting into {total_chunks} chunks (line length: {len(line)} bytes)")
        
        for chunk_idx, chunk in enumerate(chunks):
            # Format: CHUNK:line_num:chunk_idx:total_chunks:data
            chunk_msg = f"CHUNK:{line_num}:{chunk_idx}:{total_chunks}:{chunk}"
            
            success = self._send_ble_message_with_retry(chunk_msg)
            if not success:
                print(f"❌ Failed to send chunk {chunk_idx+1}/{total_chunks}")
                return False
            
            print(f"   ✅ Sent chunk {chunk_idx+1}/{total_chunks} ({len(chunk)} bytes)")
            time.sleep(0.025)  # Slightly longer delay between chunks
        
        return True
    
    def _send_ble_message_with_retry(self, message, max_retries=3):
        """Send a message via BLE with retry logic"""
        for attempt in range(max_retries):
            try:
                if not self.notify_char.notifying:
                    print(f"⚠️ Notifications disabled during send")
                    return False
                
                val = [ord(c) for c in message]
                self.notify_char.value = val
                self.notify_char.PropertiesChanged(
                    GATT_CHRC_IFACE,
                    {"Value": dbus.Array(val, signature="y")},
                    []
                )
                return True
                
            except Exception as e:
                if attempt < max_retries - 1:
                    print(f"⚠️ Send failed (attempt {attempt + 1}/{max_retries}), retrying: {e}")
                    time.sleep(0.05)
                else:
                    print(f"❌ BLE send error after {max_retries} attempts: {e}")
                    return False
        
        return False
    
    def _send_ble_message(self, message):
        """Send a message via BLE with error handling (no retry)"""
        try:
            if not self.notify_char.notifying:
                print(f"⚠️ Attempted to send while notifications disabled: {message[:50]}")
                return False
            
            val = [ord(c) for c in message]
            self.notify_char.value = val
            self.notify_char.PropertiesChanged(
                GATT_CHRC_IFACE,
                {"Value": dbus.Array(val, signature="y")},
                []
            )
            return True
        except Exception as e:
            print(f"❌ BLE send error: {e}")
            return False
    
    def stop_sending(self):
        """Stop sending files"""
        was_sending = self.is_sending
        self.is_sending = False
        
        if self.send_thread and was_sending:
            print("⏳ Stopping file transmission...")
            self.send_thread.join(timeout=2.0)
        
        print("🛑 File sending stopped")


# ----------------- CSV Directory Configuration Server -> STANDALONE function -----------------
def csv_dir_config_server():
    """Simple TCP server to receive CSV directory from C++"""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('127.0.0.1', 65436))
    s.listen(1)
    print("📁 CSV directory config server listening on port 65436")

    while True:
        try:
            conn, _ = s.accept()
            directory = conn.recv(1024).decode('utf-8').strip()
            print(f"📁 Received CSV directory: {directory}")

            if file_sender:
                file_sender.set_csv_directory(directory)

            conn.close()
        except Exception as e:
            print(f"⚠️ CSV dir config error: {e}")
# Server to receive specific file from C++
def specific_file_server():
    """TCP server to receive specific file path from C++ and send it immediately"""
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('127.0.0.1', 65437))
    s.listen(5)
    print("📄 Specific file server listening on port 65437")

    while True:
        try:
            conn, addr = s.accept()
            file_path = conn.recv(2048).decode('utf-8').strip()
            print(f"📄 Received file path from C++ {addr}: {file_path}")

            if file_sender:
                success = file_sender.send_specific_file(file_path)
                # Send confirmation back to C++
                response = "OK\n" if success else "FAIL\n"
                conn.send(response.encode('utf-8'))
            else:
                print("⚠️ File sender not initialized")
                conn.send("FAIL\n".encode('utf-8'))

            conn.close()
        except Exception as e:
            print(f"⚠️ Specific file server error: {e}")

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
            self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server_socket.bind(('127.0.0.1', self.port))
            self.server_socket.listen(1)
            self.server_socket.settimeout(10.0)
            
            print(f"📡 Settings server listening on port {self.port}...")
            
            conn, addr = self.server_socket.accept()
            print(f"✅ C++ connected from {addr}")
            
            message = self.settings_data + "\n"
            conn.send(message.encode('utf-8'))
            print(f"✅ Sent {len(message)} bytes to C++")
            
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

# ----------------- Update Forwarding Server -----------------
class UpdateForwardingServer:
    """Receives updates from C++ and forwards to app via BLE"""
    def __init__(self, notify_char, port=65435):
        self.port = port
        self.notify_char = notify_char
        self.server_thread = None
        self.running = False
        
    def start(self):
        """Start listening for C++ updates"""
        self.running = True
        self.server_thread = threading.Thread(target=self._listen_loop, daemon=True)
        self.server_thread.start()
        print(f"📡 Update forwarding server started on port {self.port}")
    
    def stop(self):
        """Stop the update server"""
        self.running = False
        if self.server_thread:
            self.server_thread.join(timeout=1.0)
    
    def _listen_loop(self):
        """Listen for updates from C++ and forward to BLE"""
        try:
            server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            server_socket.bind(('127.0.0.1', self.port))
            server_socket.listen(1)
            server_socket.settimeout(1.0)
            
            print(f"⏳ Update server waiting for C++ connection on port {self.port}...")
            
            conn = None
            while self.running:
                try:
                    if conn is None:
                        conn, addr = server_socket.accept()
                        print(f"✅ C++ connected for updates from {addr}")
                        conn.settimeout(0.1)
                    
                    try:
                        data = conn.recv(1024).decode('utf-8')
                        if not data:
                            # Only close if we get EOF (socket actually closed)
                            print("⚠️ C++ update connection closed (EOF)")
                            conn.close()
                            conn = None
                            continue
                        
                        # Process each line in the received data
                        for line in data.split('\n'):
                            line = line.strip()
                            
                            if not line:
                                continue
                            
                            if line.startswith("MULTI_UPDATE:"):
                                self._forward_multi_update(line)
                            elif line.startswith("UPDATE:"):
                                self._forward_update(line)
                    
                    except socket.timeout:
                        # Timeout is normal - just means no data right now
                        continue
                    except Exception as e:
                        # Only on actual errors, close connection
                        print(f"⚠️ Connection error: {e}")
                        if conn:
                            conn.close()
                            conn = None
                
                except socket.timeout:
                    # Server socket timeout - normal, continue waiting
                    continue
                except Exception as e:
                    print(f"⚠️ Accept error: {e}")
                    if conn:
                        conn.close()
                        conn = None
                    time.sleep(1)
            
            if conn:
                conn.close()
            server_socket.close()
            print("📡 Update forwarding server stopped")
            
        except Exception as e:
            print(f"❌ Update server error: {e}")
    
    def _forward_update(self, update_line):
        """Forward single update to app via BLE"""
        update_data = update_line.replace("UPDATE:", "").strip()
        #print(f"📤 Forwarding to app: {update_data}")
        
        if self.notify_char.notifying:
            val = [ord(c) for c in update_data]
            self.notify_char.value = val
            self.notify_char.PropertiesChanged(
                GATT_CHRC_IFACE,
                {"Value": dbus.Array(val, signature="y")},
                []
            )
            #print(f"✅ Sent via BLE: {update_data}")
        else:
            print("⚠️ BLE notifications not enabled - update queued")
            command_queue.put(update_data)
    
    def _forward_multi_update(self, update_line):
        """Forward multiple updates to app via BLE"""
        values_str = update_line.replace("MULTI_UPDATE:", "").strip()
        
        print("\n" + "="*60)
        print("📦 RECEIVED MULTIPLE UPDATES FROM C++")
        print("="*60)
        
        keys = ["END_OF_TRIAL", "TRIAL_NUMBER", "HOME", "FIXATE", "MOVE", 
                "IMAGINE_MOVEMENT", "THERAPY_STAGE", "TARGET", "POSITION", 
                "CONGRATS_LEVEL", "REST"]
        
        values = values_str.split(';')
        
        if len(values) == len(keys):
            for key, value in zip(keys, values):
                print(f"  🔥 {key:20s} = {value}")
        else:
            print(f"  ⚠️ Expected {len(keys)} values, got {len(values)}")
        
        print("="*60)
        
        if self.notify_char.notifying:
            val = [ord(c) for c in values_str]
            self.notify_char.value = val
            self.notify_char.PropertiesChanged(
                GATT_CHRC_IFACE,
                {"Value": dbus.Array(val, signature="y")},
                []
            )
            print(f"✅ Sent via BLE: {values_str}\n")
        else:
            print("⚠️ BLE notifications not enabled\n")
            command_queue.put(values_str)

# ----------------- Simple Position TCP Server -----------------
class PositionServer:
    """Receives position data from C++ and queues for BLE transmission"""
    def __init__(self, port=65432):
        self.port = port
        
    def start_server(self):
        """Start TCP server to receive position data from C++"""
        server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server_socket.bind(('127.0.0.1', self.port))
        server_socket.listen(1)
        
        print(f"📡 Position Server listening on port {self.port}...")
        while True:  # Keep accepting new connections
            try:
                print("   Waiting for C++ connection...")
                conn, addr = server_socket.accept()
                print(f"✅ Connected to C++ client: {addr}")
                print("📊 Ready to receive position data and impedance data\n")

                buffer = ""
                try:
                    while True:
                        data = conn.recv(1024).decode('utf-8')
                        if not data:
                            print("\n🔌 Connection closed by C++")
                            break  # Break inner loop, but continue outer loop

                        buffer += data

                        # Process complete lines
                        while '\n' in buffer:
                            line, buffer = buffer.split('\n', 1)
                            line = line.strip()

                            if not line:
                                continue

                            # Handle both impedance and position data
                            try:
                                if ';' in line:
                                    # Impedance data (semicolon-separated values)
                                    print(f"\n📊 Impedance Data Received: {line}")
                                    command_queue.put(line)
                                    print(f"   ✅ Queued for BLE transmission\n")
                                else:
                                    # Position data (single float)
                                    position = float(line)
                                    position_queue.put(f"{position:.2f}")
                                    print(f"\r🎯 Arm Position: {position:>8.2f}   ", end='', flush=True)

                            except ValueError:
                                # Not a simple float or impedance data, might be a command
                                if line == "START_ARM":
                                    print("\n💪 Received START_ARM confirmation from C++")
                                    command_queue.put("START_ARM")
                                else:
                                    print(f"\n⚠️ Received non-numeric data: {line}")

                except Exception as e:
                    print(f"\n❌ Connection error: {e}")
                finally:
                    conn.close()
                    print("🔄 Ready for new connection...\n")
                    # Loop continues, will accept() again

            except KeyboardInterrupt:
                print("\n\n⏹️ Server stopping (Ctrl+C pressed)...")
                break
            except Exception as e:
                print(f"\n❌ Accept error: {e}")
                time.sleep(1)  # Brief pause before retrying

        server_socket.close()
        print("\n📡 Position Server closed")

# ----------------- Main -----------------
def main():
    global file_sender, update_server, position_server
    
    print("=" * 60)
    print("🎯 BLE Data Server - Simplified ARM Position Streaming")
    print("=" * 60)
    print("📡 Position Server: localhost:65432")
    print("🔵 BLE Service UUID:", SERVICE_UUID)
    print("=" * 60)
    print("✅ Supports:")
    print("   - START_ARM: Stream arm position to BLE")
    print("   - STOP_ARM: Stop arm position streaming")
    print("   - START_IMP: Impedance measurement")
    print("   - SEND_FILE: Transmit CSV files via BLE")
    print("=" * 60)
    print()
    
    # Initialize BLE
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()

    app = Application(bus)
    service = Service(0, SERVICE_UUID, bus)
    notify_char = Characteristic(NOTIFY_CHAR_UUID, ["notify"], 0, service, bus)
    write_char = Characteristic(WRITE_CHAR_UUID, ["write", "write-without-response"], 1, service, bus)
    
    # Start test command server
    test_thread = threading.Thread(target=command_test_server, args=(write_char,), daemon=True)
    test_thread.start()
    # Start CSV directory config server
    csv_dir_thread = threading.Thread(target=csv_dir_config_server, daemon=True)
    csv_dir_thread.start()

    service.add_characteristic(notify_char)
    service.add_characteristic(write_char)
    app.add_service(service)
    # Start specific file server
    specific_file_thread = threading.Thread(target=specific_file_server, daemon=True)
    specific_file_thread.start()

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
        print("❌ GATT Manager not found – run bluetoothd with -E flag")
        return

    service_manager = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, adapter_path), GATT_MANAGER_IFACE)
    ad_manager = dbus.Interface(bus.get_object(BLUEZ_SERVICE_NAME, adapter_path), LE_ADVERTISING_MANAGER_IFACE)

    registration_ok = {"app": False, "ad": False}
    
    # Initialize update forwarding server
    update_server = UpdateForwardingServer(notify_char, port=65435)
    update_server.start()

    def on_register_app_success():
        print("🎉 BLE GATT app registered")
        registration_ok["app"] = True

    def on_register_app_error(e):
        print("❌ BLE registration failed:", repr(e))

    def on_register_ad_success():
        print("🎉 BLE Advertisement registered")
        registration_ok["ad"] = True

    def on_register_ad_error(e):
        print("❌ BLE Advertisement failed:", repr(e))

    print("🔄 Registering BLE GATT application...")
    service_manager.RegisterApplication(app.get_path(), {},
                                        reply_handler=on_register_app_success,
                                        error_handler=on_register_app_error)

    advertisement = Advertisement(bus, 0)
    ad_manager.RegisterAdvertisement(advertisement.get_path(), {},
                                     reply_handler=on_register_ad_success,
                                     error_handler=on_register_ad_error)

    # Initialize and start Position Server
    position_server = PositionServer(port=65432)
    position_thread = threading.Thread(target=position_server.start_server, daemon=True)
    position_thread.start()

    print("\n✅ Server running... (Ctrl+C to stop)")
    main_loop = GLib.MainLoop()
    try:
        main_loop.run()
    except KeyboardInterrupt:
        print("\n⏹️ Shutting down...")

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        import traceback
        print("❌ Fatal error in main():", repr(e))
        traceback.print_exc()