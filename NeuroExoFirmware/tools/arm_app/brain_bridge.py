"""Localhost line protocol so the BeagleBone EEG app (Brain-eNet, C++) can drive the arm.

Runs the same Controller as the arm app (safety checks, home-before-calibrate, CSV logs),
so the EEG app never speaks BLE itself. One request line -> one reply line:

    CONNECT [sim|AA:BB:CC:DD:EE:FF]   -> OK | ERR <reason>   (no argument: find Nano33BLE_Master)
    START <mode> <setting> <target>   -> OK | ERR <reason>   mode: resistive assistive neutral calibrate demo home
                                         (START calibrate 1 0: patient moves to their max, then the sweep)
    STOP                              -> OK | ERR <reason>
    INTENT                            -> OK 1 | OK 0   (1: the arm app's "Intent to move" was pressed
                                         since the last INTENT; reading clears it. Fake EEG intent.)
    STATUS -> OK <angle> <active> <calibrated> <fault> <fresh> <busy> <cal_top> <effort> <result> <message>

<active> etc. are 0/1; <busy> is 1 while a start/stop/home-then-calibrate is still pending.
<cal_top> is the top of the range this bridge saw calibrated (0 if none); <effort> the patient's
effort in N*m; <result> how the last trial ended (target_reached, patient_resisting, safety_fault,
trial_timeout, nano_link_lost, calibration_complete, ... or - if none yet).

Usage: python3 brain_bridge.py [--port 12000] [--logs DIR]
"""

import argparse
import asyncio
from pathlib import Path
import signal
import socketserver
import sys
import threading
import time

from controller import Runtime
from protocol import Status

TIMEOUTS = {"CONNECT": 30, "START": 5, "STOP": 5}


async def fresh_state(controller):
    # Read on the device loop: the cached snapshot lags a just-sent START/STOP by up to 50 ms.
    result = controller.trials[0]["result"] if controller.trials else "-"
    return controller.snapshot(), bool(controller.pending) or controller.after_home is not None, result


def handle(runtime, line):
    words = line.split()
    if not words:
        return "ERR empty request"
    verb = words[0].upper()
    if verb == "INTENT":
        runtime.intent_asked = time.monotonic()
        pressed = runtime.intent.is_set()
        runtime.intent.clear()
        return "OK %d" % pressed
    if verb == "STATUS":
        s, busy, result = asyncio.run_coroutine_threadsafe(fresh_state(runtime.controller), runtime.loop).result(timeout=2)
        flags = (s["active"], s["calibrated"], s["status"] & Status.SAFETY_FAULT, s["fresh"], busy)
        message = " ".join(str(s["message"]).split())
        cal_top = runtime.controller.cal_range[1] if runtime.controller.cal_range else 0
        return "OK %g %s %g %.2f %s %s" % (s["angle"], " ".join(str(int(bool(f))) for f in flags), cal_top,
                                          s["effort_nm"], result or "-", message)
    try:
        if verb == "CONNECT":
            target = words[1] if len(words) > 1 else ""
            kwargs = {"source": "simulation"} if target == "sim" else {"source": "bluetooth", "identifier": target}
        elif verb == "START" and len(words) == 4:
            kwargs = {"mode": words[1].lower(), "setting": int(words[2]), "target": int(words[3])}
        elif verb == "STOP" and len(words) == 1:
            kwargs = {}
        else:
            return "ERR unknown request: " + line.strip()
        result = runtime.submit(verb.lower(), **kwargs).result(timeout=TIMEOUTS[verb])
    except Exception as exc:  # bad numbers, KeyError mode names, timeouts
        return "ERR %s" % (" ".join(str(exc).split()) or type(exc).__name__)
    return "OK" if result["ok"] else "ERR " + " ".join(result["error"].split())


def start_server(runtime, port):
    """Serve the line protocol on 127.0.0.1:port in a background thread; returns the server."""

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            started = False
            try:
                for raw in self.rfile:
                    line = raw.decode("utf-8", "replace")
                    reply = handle(runtime, line)
                    started = started or (reply == "OK" and line.split()[:1] in (["START"], ["start"]))
                    self.wfile.write((reply + "\n").encode())
            finally:
                # The client that started motion exited or crashed: don't leave it running without
                # its owner. Read-only clients (status screens) leave other clients' trials alone.
                if started and runtime.controller.connected:
                    print("Client left; stop:", handle(runtime, "STOP"), flush=True)

    socketserver.TCPServer.allow_reuse_address = True
    # The phone server keeps its socket open; a non-daemon handler thread would block exit forever.
    socketserver.ThreadingTCPServer.daemon_threads = True
    # Localhost only: anything that can reach this port can move the arm.
    server = socketserver.ThreadingTCPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=12000)
    parser.add_argument("--logs", default=str(Path(__file__).resolve().parent / "telemetry_data"))
    args = parser.parse_args()
    runtime = Runtime(args.logs)
    # systemd/pkill stop: exit through the finally below so the Nano is disconnected. A killed
    # process leaves BlueZ holding the link and the Nano stops advertising until it is cleared.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    server = start_server(runtime, args.port)
    print("Arm bridge on 127.0.0.1:%d, trial logs in %s" % (args.port, args.logs), flush=True)
    try:
        threading.Event().wait()
    finally:
        server.shutdown()
        server.server_close()
        runtime.close()


if __name__ == "__main__":
    main()
