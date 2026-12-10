#!/usr/bin/env python3
"""
Test keystroke sender — connects to the HID keyboard's Unix socket
and sends keystrokes. Run this in a SECOND terminal while
ble_hid_keyboard.py is running and the iPhone is connected.

Usage:
    sudo python3 test_keystroke.py
"""

import socket
import time

SOCKET_PATH = "/tmp/hid_keyboard.sock"

# HID keycodes for the letters we want to type
KEYS = {
    'h': '0x0b',
    'e': '0x08',
    'l': '0x0f',
    'o': '0x12',
}

def send_command(cmd):
    """Send a single command string to the keyboard socket."""
    try:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.connect(SOCKET_PATH)
        s.sendall((cmd + "\n").encode('utf-8'))
        s.close()
        print(f"  → sent: {cmd}")
    except FileNotFoundError:
        print(f"❌ Socket not found at {SOCKET_PATH}")
        print("   Is ble_hid_keyboard.py running?")
        return False
    except ConnectionRefusedError:
        print(f"❌ Connection refused — socket exists but no one is listening")
        return False
    return True


def main():
    print("=" * 50)
    print("🎹  HID Keyboard Test Sender")
    print("=" * 50)
    print()
    print("Make sure:")
    print("  1. ble_hid_keyboard.py is running (first terminal)")
    print("  2. iPhone is connected (you saw '✅ CONNECTED')")
    print("  3. A text input field is focused on your iPhone")
    print()
    input("Press ENTER to start typing 'hello' + Enter…")
    print()

    # Type h-e-l-l-o
    for char in "hello":
        keycode = KEYS[char]
        send_command(f"press:{keycode}")
        time.sleep(0.15)   # small delay so iOS registers each key individually

    # Press Enter
    print()
    print("  Sending Enter…")
    send_command("click")

    print()
    print("✅ Done! Check your iPhone — 'hello' should have appeared.")
    print("=" * 50)


if __name__ == "__main__":
    main()
