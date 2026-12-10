#!/usr/bin/env python3
"""
Mock Arm Hardware Server — listens on 0.0.0.0:11999

Arm hardware protocol (tab-separated, newline-terminated):
  ./main sends:           mock responds:
  "0\\t<val>\\t\\n"    →  "0\\t<pos>\\t<pos>\\n"    read position (no auto-movement)
  "1\\t<vel>\\t\\n"    →  "0\\t<pos>\\t<pos>\\n"    move at velocity
  "3\\t<val>\\t\\n"    →  "34\\t0\\t0\\n"            set mode
  "4\\t<val>\\t\\n"    →  "0\\t0\\t0\\n"             home / reset to 50.0
  "7\\t<val>\\t\\n"    →  "34\\t0\\t0\\n"            status check (always returns ready)
  "8\\t<val>\\t\\n"    →  "0\\t0\\t0\\n"             shutdown ack

NOTE: cmd 0 (read position) just returns the current position as-is.
      The arm only moves when YOU type a number, or when ./main sends cmd 1 (velocity).
      During Arm_setup() max-position detection, type increasing numbers
      (e.g. 20, 40, 60, 80, 100) to simulate the user pushing the arm to max.

Terminal commands while running:
  <number 0-100>  – manually set the arm position
  pos / p         – print current position
  quit / q        – exit
"""

import socket
import threading
import time
import sys

# ── Config ────────────────────────────────────────────────────────────────────
ARM_SERVER_HOST = "0.0.0.0"
ARM_SERVER_PORT = 11999
# ─────────────────────────────────────────────────────────────────────────────

current_position = 0.0
position_lock    = threading.Lock()
running          = True

# Tracks the last brake/release command so cmd 7 responds correctly:
#   "braked"   → cmd 3 was last → cmd 7 returns "34..." (stopped)
#   "released" → cmd 4 was last → cmd 7 returns "0..."  (live/moving)
#   "init"     → startup        → cmd 7 returns "34..." (not yet live)
arm_mode      = "init"
arm_mode_lock = threading.Lock()


# ─── Arm hardware protocol ────────────────────────────────────────────────────
#
# Derived from protocolTesting() and Arm_setup() in Hardware_Interface.cpp:
#
#  Arm_setup() sequence:
#    cmd 3  → brake/prepare         → expects "34..."
#    cmd 7  → poll until braked     → expects "34..."  (loops until "34")
#    cmd 0  → read position (loop)  → expects "0\tpos\tpos"
#    cmd 4  → release/home          → expects "0..."
#    cmd 7  → poll until live       → expects "34..."  (Arm_setup polls for 34 here too)
#
#  protocolTesting() inner loop:
#    cmd 1  → move at velocity      → expects "0\tpos\tpos"  (third token = position)
#
#  protocolTesting() brake sequence (Set_37):
#    cmd 3  → brake                 → expects "34..."
#    cmd 7  → poll until "34"       → loops until response starts with "34"
#
#  protocolTesting() release/home sequence (Set_47):
#    cmd 4  → release/home          → expects "0..."
#    cmd 7  → poll until "0"        → loops until response starts with "0"
#
# ─────────────────────────────────────────────────────────────────────────────

def process_arm_command(raw: str) -> str:
    global current_position, arm_mode

    parts = raw.strip().split("\t")
    if len(parts) < 2:
        parts = raw.strip().split()
    if not parts:
        return "0\t0.000000\t0.000000\n"

    try:
        cmd_num = int(parts[0].strip())
        value   = float(parts[1].strip()) if len(parts) > 1 and parts[1].strip() else 0.0
    except (ValueError, IndexError):
        return "0\t0.000000\t0.000000\n"

    with position_lock:
        pos = current_position

    if cmd_num == 0:
        # Read position — no movement, just return current pos.
        # Used by Arm_setup() during max-position detection loop.
        # Type increasing numbers in the terminal to simulate pushing the arm.
        response = f"0\t{pos:.6f}\t{pos:.6f}\n"

    elif cmd_num == 1:
        # Move at velocity — main movement command in protocolTesting().
        # Response third token is read back as the new position.
        pos += value * 2.0
        pos = max(0.0, min(100.0, pos))
        with position_lock:
            current_position = pos
        response = f"0\t{pos:.6f}\t{pos:.6f}\n"

    elif cmd_num == 3:
        # BRAKE — arm is stopped/locked.
        # Used in Arm_setup() and protocolTesting() Set_37.
        # After this, cmd 7 must return "34..." until cmd 4 releases it.
        with arm_mode_lock:
            arm_mode = "braked"
        print("\n[ARM]  cmd 3: BRAKED")
        print("> ", end="", flush=True)
        response = "34\t0.000000\t0.000000\n"

    elif cmd_num == 4:
        # RELEASE / HOME — arm is live and returning to home position.
        # Used in Arm_setup() and protocolTesting() Set_47.
        # After this, cmd 7 must return "0..." so the C++ poll loop exits.
        with arm_mode_lock:
            arm_mode = "released"
        with position_lock:
            current_position = 0.0
        print("\n[ARM]  cmd 4: RELEASED / homing to 0.0")
        print("> ", end="", flush=True)
        response = "0\t0.000000\t0.000000\n"

    elif cmd_num == 7:
        # STATUS POLL — response depends entirely on last brake/release command:
        #
        #   arm_mode == "braked" or "init":
        #     → return "34..."  (C++ polling for "34" will exit its loop)
        #
        #   arm_mode == "released":
        #     → return "0\tpos\tpos"  (C++ polling for "0" will exit its loop)
        #
        with arm_mode_lock:
            mode = arm_mode
        with position_lock:
            pos = current_position

        if mode == "released":
            # protocolTesting() Set_47 polls until response[0] == "0"
            print(f"\n[ARM]  cmd 7: status → 0 (released/live), pos={pos:.2f}")
            response = f"0\t{pos:.6f}\t{pos:.6f}\n"
        else:
            # "braked" or "init" — both Arm_setup() and Set_37 poll until "34"
            print(f"\n[ARM]  cmd 7: status → 34 (braked), pos={pos:.2f}")
            response = "34\t0.000000\t0.000000\n"
        print("> ", end="", flush=True)

    elif cmd_num == 8:
        # closeTCPConnection() shutdown sequence — just acknowledge
        response = "0\t0.000000\t0.000000\n"

    else:
        with position_lock:
            pos = current_position
        response = f"0\t{pos:.6f}\t{pos:.6f}\n"

    return response


def handle_client(conn: socket.socket, addr):
    print(f"\n[ARM]  ./main connected from {addr}")
    print("> ", end="", flush=True)
    buffer = ""
    try:
        while running:
            conn.settimeout(0.1)
            try:
                data = conn.recv(1024).decode("utf-8")
            except socket.timeout:
                continue
            except (ConnectionResetError, OSError):
                break
            if not data:
                break
            buffer += data
            while "\n" in buffer:
                line, buffer = buffer.split("\n", 1)
                line = line.strip()
                if not line:
                    continue
                response = process_arm_command(line)
                try:
                    conn.sendall(response.encode("utf-8"))
                except OSError:
                    return
    finally:
        conn.close()
        print(f"\n[ARM]  ./main disconnected from {addr}")
        print("> ", end="", flush=True)


def server_loop():
    global running
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        srv.bind((ARM_SERVER_HOST, ARM_SERVER_PORT))
    except OSError as e:
        print(f"\n❌  Cannot bind to port {ARM_SERVER_PORT}: {e}")
        running = False
        return
    srv.listen(5)
    srv.settimeout(1.0)
    print(f"[ARM]  Listening on port {ARM_SERVER_PORT} — waiting for ./main...")

    while running:
        try:
            conn, addr = srv.accept()
            t = threading.Thread(target=handle_client, args=(conn, addr), daemon=True)
            t.start()
        except socket.timeout:
            continue
        except Exception as e:
            if running:
                print(f"[ARM]  Accept error: {e}")
    srv.close()


# ─── Terminal input ───────────────────────────────────────────────────────────

def print_banner():
    print("=" * 60)
    print("🦾  Mock Arm Hardware Server")
    print(f"    Listening on port {ARM_SERVER_PORT}")
    print("=" * 60)
    print("Commands:")
    print("  <number 0-100>  – set arm position")
    print("  pos / p         – show current position")
    print("  quit / q        – exit")
    print()
    print("During Arm_setup() max-position detection, type")
    print("increasing numbers to simulate the arm being pushed.")
    print("=" * 60)


def input_loop():
    # ── global declarations must come before any use of the variable ──
    global current_position, running

    print("\n> ", end="", flush=True)

    for line in sys.stdin:
        if not running:
            break
        cmd = line.strip()
        if not cmd:
            print("> ", end="", flush=True)
            continue

        if cmd in ("quit", "q"):
            print("🛑 Shutting down...")
            running = False
            break
        elif cmd in ("pos", "p"):
            with position_lock:
                print(f"📍 Current position: {current_position:.2f}")
        else:
            try:
                pos = float(cmd)
                if pos < 0.0 or pos > 100.0:
                    print("❌ Position must be between 0 and 100")
                else:
                    with position_lock:
                        current_position = pos
                    print(f"✏️  Position set to {pos:.2f}")
            except ValueError:
                print(f"❓ Unknown command: '{cmd}'")

        if running:
            print("> ", end="", flush=True)

    running = False


def main():
    global running  # declared first before any read or write of this variable
    print_banner()
    server_thread = threading.Thread(target=server_loop, daemon=True)
    server_thread.start()
    time.sleep(0.5)
    if not running:
        return
    try:
        input_loop()
    except KeyboardInterrupt:
        print("\n⏹ Interrupted.")
        running = False
    server_thread.join(timeout=2.0)
    print("✅ Mock arm stopped.")


if __name__ == "__main__":
    main()