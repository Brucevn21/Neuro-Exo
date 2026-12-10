"""Stand-in for the phone app: drives the BeagleBone (neuroexoserver) over BLE from this laptop.

Sends the app's exact command strings and handles the BeagleBone's key=value updates, so a full
session (settings -> impedance -> START_SEQUENCE -> trials -> save data) runs without a phone.

Browser app (the phone app's screens; reconnects like the app):
    .venv/bin/python phone_sim.py --web            then open the printed link
Terminal:
    .venv/bin/python phone_sim.py [--log FILE]     then type a command and press Enter:
    settings Procedure=Testing Mode=Assistive Level=Low ...   SEND_SETTINGS (defaults below, overridable)
    imp        START_IMP              (start the impedance check)
    next       STOP_IMP, 1 s, START_SEQUENCE   (the app's "Next Stage" button)
    run Mode=Assistive ...   settings (as above), 1 s, START_SEQUENCE: starts the whole session
    stop       EMERGENCY_STOP         (also Ctrl+C: sent before exiting)
    q          quit
Anything else is sent as typed (e.g. END_STAGE, DEBUG_ARM, ARM_HOME, ARM_STOP, CLEAR_FAULT).
"""

import argparse
import asyncio
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import queue
import re
import secrets
import sys
import threading
import time

from bleak import BleakClient, BleakScanner

NAME = "beagleboneBLE"
SERVICE_UUID = "12345678-1234-1234-1234-123456789abc"
NOTIFY_UUID = "abcd1234-5678-1234-5678-abcdef123456"
WRITE_UUID = "ef125678-1234-5678-1234-abcdef654321"
# The clinician settings screen's defaults (settings-clin.jsx), with Procedure set for a test session.
DEFAULT_SETTINGS = {"Random": "20", "Blockspd": "10", "FixationPeriod": "4", "Procedure": "Testing",
                    "Mode": "Position Follow", "Level": "Low", "Task": "Tracking", "Hand": "Right"}
# Updates sent many times a second; shown only when they change, to keep the screen readable.
NOISY = ("position=", "effort=", "arm_state=", "impedance")
HERE = Path(__file__).resolve().parent
RECONNECT_DELAY_S = 3  # BLEContext.RECONNECT_DELAY_MS


def settings_command(words):
    settings = dict(DEFAULT_SETTINGS)
    for word in words:
        key, _, value = word.partition("=")
        if not value:
            raise ValueError("settings take key=value, got " + word)
        settings[key] = value
    return "SEND_SETTINGS:" + ";".join("%s=%s" % kv for kv in settings.items())


class Link:
    """The BLE link to the BeagleBone, shared by the terminal and the browser app."""

    def __init__(self, log_path, adapter=None):
        self.radio = {"bluez": {"adapter": adapter}} if adapter else {}
        self.log = open(log_path, "a", buffering=1) if log_path else None
        self.client = None
        self.loop = None
        self.last = {}
        self.listeners = []  # one queue per open browser page
        self.lock = threading.Lock()

    def show(self, line):
        stamped = time.strftime("%H:%M:%S ") + line
        print(stamped, flush=True)
        if self.log:
            self.log.write(stamped + "\n")

    def publish(self, event):
        with self.lock:
            for q in self.listeners:
                q.put(event)

    def on_notify(self, _, data):
        text = data.decode("utf-8", "replace").strip()
        self.publish(("data", text))  # the page parses it exactly as the app does
        # The app splits each notification on spaces (BLEContext.handleNotification).
        for item in text.split(" "):
            key = item.split("=", 1)[0]
            if item.startswith(NOISY) and self.last.get(key) == item:
                continue
            self.last[key] = item
            self.show("<- " + item)

    async def send(self, command):
        if not (self.client and self.client.is_connected):
            raise ConnectionError("not connected to the BeagleBone")
        await self.client.write_gatt_char(WRITE_UUID, command.encode(), response=True)
        self.show("-> " + command)

    async def connect(self):
        self.show("Scanning for %s..." % NAME)
        self.publish(("link", "scanning"))
        # The laptop often gets the advertisement without the name (it is in the scan response), so
        # also match the app's service UUID, which the phone app's own scan would see as the same device.
        device = await BleakScanner.find_device_by_filter(
            lambda d, adv: d.name == NAME or SERVICE_UUID in adv.service_uuids, timeout=20, **self.radio)
        if device is None:
            raise ConnectionError("%s not found: is neuroexoserver running and no phone connected?" % NAME)
        dropped = asyncio.Event()

        def on_drop(_):
            self.show("!! BLE link to the BeagleBone dropped")
            self.publish(("link", "reconnecting"))
            self.loop.call_soon_threadsafe(dropped.set)

        self.client = BleakClient(device, timeout=30, disconnected_callback=on_drop, **self.radio)
        await self.client.connect()
        await self.client.start_notify(NOTIFY_UUID, self.on_notify)
        self.show("Connected to %s (%s)." % (NAME, device.address))
        self.publish(("link", "connected"))
        return dropped

    async def keep_connected(self):
        """Browser mode: connect, and reconnect after a drop, like the app's BLEContext."""
        while True:
            try:
                await (await self.connect()).wait()
            except Exception as exc:  # not found, timeouts, BlueZ errors: retry like the app
                self.show("!! " + (str(exc) or type(exc).__name__))
                self.publish(("link", "reconnecting"))
                if self.client:
                    try:
                        await self.client.disconnect()
                    except Exception:
                        pass
            await asyncio.sleep(RECONNECT_DELAY_S)


def web_server(link, port):
    token = secrets.token_urlsafe(18)
    session_dir = HERE / "session_files" / time.strftime("%Y%m%d-%H%M%S")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def authorized(self):
            supplied = self.headers.get("X-Token") or self.path.partition("t=")[2]
            return secrets.compare_digest(supplied.encode(), token.encode())

        def reply(self, code, body=b"", kind="text/plain"):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                return self.reply(200, (HERE / "web" / "phone.html").read_bytes(), "text/html; charset=utf-8")
            if not self.path.startswith("/events") or not self.authorized():
                return self.reply(404)
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            q = queue.Queue()
            state = "connected" if link.client and link.client.is_connected else "reconnecting"
            q.put(("link", state))
            with link.lock:
                link.listeners.append(q)
            try:
                while True:
                    try:
                        kind, text = q.get(timeout=15)
                        self.wfile.write(("event: %s\ndata: %s\n\n" % (kind, text)).encode())
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                    self.wfile.flush()
            except OSError:  # page closed
                pass
            finally:
                with link.lock:
                    link.listeners.remove(q)

        def do_POST(self):
            if not self.authorized():
                return self.reply(403)
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            if self.path == "/send":
                future = asyncio.run_coroutine_threadsafe(link.send(str(body["command"])), link.loop)
                try:
                    future.result(timeout=10)
                except Exception as exc:
                    return self.reply(503, (str(exc) or type(exc).__name__).encode())
                return self.reply(200)
            if self.path == "/save":  # session data the app would upload to the cloud
                name = re.sub(r"[^A-Za-z0-9_.-]", "_", str(body["name"]))[:80]
                session_dir.mkdir(parents=True, exist_ok=True)
                (session_dir / name).write_text(str(body["text"]))
                link.show("saved %s" % (session_dir / name))
                return self.reply(200, str(session_dir / name).encode())
            self.reply(404)

    ThreadingHTTPServer.daemon_threads = True
    # Localhost only: anything that can reach this page can move the arm.
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    link.show("App: http://127.0.0.1:%d/#%s  (keep the link private; it can move the arm)" % (port, token))


async def terminal(link):
    loop = asyncio.get_running_loop()
    try:
        await link.connect()
    except ConnectionError as exc:
        sys.exit(str(exc))
    link.show("Type a command (help: see top of this file).")
    try:
        while link.client.is_connected:
            line = await loop.run_in_executor(None, sys.stdin.readline)
            if not line:  # input closed: quit (and disconnect) instead of holding the link
                break
            words = line.split()
            if not words:
                continue
            verb = words[0].lower()
            try:
                if verb == "q":
                    break
                elif verb == "settings":
                    await link.send(settings_command(words[1:]))
                elif verb == "imp":
                    await link.send("START_IMP")
                elif verb == "next":
                    await link.send("STOP_IMP")
                    await asyncio.sleep(1)
                    await link.send("START_SEQUENCE")
                elif verb == "run":
                    await link.send(settings_command(words[1:]))
                    await asyncio.sleep(1)
                    await link.send("START_SEQUENCE")
                elif verb == "stop":
                    await link.send("EMERGENCY_STOP")
                else:
                    await link.send(" ".join(words))
            except (ValueError, ConnectionError) as exc:
                link.show("!! " + str(exc))
    except (KeyboardInterrupt, asyncio.CancelledError):
        if link.client.is_connected:
            await link.send("EMERGENCY_STOP")
        raise
    finally:
        await link.client.disconnect()


async def main(args):
    link = Link(args.log, args.adapter)
    link.loop = asyncio.get_running_loop()
    if not args.web:
        return await terminal(link)
    web_server(link, args.port)
    try:
        await link.keep_connected()
    finally:
        if link.client and link.client.is_connected:
            await link.send("EMERGENCY_STOP")
            await link.client.disconnect()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--log", help="also append everything shown to this file")
    parser.add_argument("--web", action="store_true", help="serve the browser app instead of the terminal")
    parser.add_argument("--port", type=int, default=8793)
    parser.add_argument("--adapter", help="Bluetooth radio for the app link, e.g. hci0 (default: the system default)")
    try:
        asyncio.run(main(parser.parse_args()))
    except KeyboardInterrupt:
        pass
