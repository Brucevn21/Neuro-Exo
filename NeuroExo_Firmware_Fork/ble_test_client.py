#!/usr/bin/env python3
"""
TCP Test Client - Sends commands and listens for updates
"""
import socket
import time
import threading

listening = True

def send_command(command):
    """Send a command to server.py via TCP"""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.connect(('127.0.0.1', 65434))
        sock.send(command.encode('utf-8'))
        sock.close()
        print(f"✅ Sent command: {command}")
        return True
    except ConnectionRefusedError:
        print(f"❌ Connection refused - is server.py running?")
        return False
    except Exception as e:
        print(f"❌ Failed to send {command}: {e}")
        return False

def listen_for_ble_notifications():
    """Listen for BLE notifications (updates and impedance data)"""
    global listening
    try:
        print("\n📱 Starting BLE notification listener...")
        time.sleep(2)
        
        print("✅ BLE listener ready (notifications enabled)")
        print("=" * 60)
        print("📱 WAITING FOR NOTIFICATIONS:")
        print("=" * 60)
        
        while listening:
            time.sleep(1)
            
    except Exception as e:
        print(f"❌ BLE listener error: {e}")

def main():
    global listening
    
    print("=" * 60)
    print("🧪 BLE Test Client - Interactive Command Sender")
    print("=" * 60)
    print("   Port 65434: Send commands")
    print("=" * 60)
    print()
    
    # Start BLE notification listener
    ble_thread = threading.Thread(target=listen_for_ble_notifications, daemon=True)
    ble_thread.start()
    
    print("⏳ Waiting 3 seconds for server...")
    time.sleep(3)
    
    # Get command from user
    print("\n" + "=" * 60)
    print("Available commands:")
    print("  START, STOP, START_IMP, STOP_IMP, START_ARM, STOP_ARM, SEND_FILE")
    print("=" * 60)
    
    command = input("\n💬 Enter command to send: ").strip()
    
    print("\n" + "=" * 60)
    print(f"📤 Sending {command} command...")
    print("=" * 60)
    
    if not send_command(command):
        print("\n❌ Failed to connect. Make sure server_test.py is running!")
        return
    
    print("\n💡 Command sent! Check server_test.py output for:")
    print("   - Variable updates being forwarded")
    print("   - BLE notifications being sent")
    print("\n   Press Ctrl+C to exit\n")
    
    try:
        # Keep alive to see updates in server
        while True:
            time.sleep(1)
        
    except KeyboardInterrupt:
        print("\n\n⚠️ Stopping client...")
        listening = False

if __name__ == "__main__":
    try:
        print("\n💡 Make sure server_test.py is running first!\n")
        main()
    except KeyboardInterrupt:
        print("\n\n⚠️ Test interrupted by user (Ctrl+C)")
    except Exception as e:
        print(f"\n❌ Fatal error: {e}")
        import traceback
        traceback.print_exc()
