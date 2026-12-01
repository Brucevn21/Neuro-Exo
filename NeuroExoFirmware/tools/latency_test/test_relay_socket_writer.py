#!/usr/bin/env python3
"""Self-check for bbb_relay.socket_writer (runs on the laptop, needs python3 dbus + gi):
frames arrive in order and >= min_gap apart; a lone frame goes out at once; a full socket keeps commands
queued (retried) but drops telemetry. Usage: python3 test_relay_socket_writer.py"""
import os, sys, time
from pathlib import Path
sys.argv = ["bbb_relay.py", "AA:AA:AA:AA:AA:AA", "BB:BB:BB:BB:BB:BB"]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import bbb_relay as r
from gi.repository import GLib
rd, wr = os.pipe()
class Fd:
    def take(self): return wr
class Char:
    def AcquireWrite(self, _o): return (Fd(), 23)
r.iface = lambda *_: Char()
put = r.socket_writer("/x/dev_N/char", min_gap_s=0.02)
got = []
GLib.io_add_watch(rd, GLib.IO_IN, lambda fd, c: got.append((time.monotonic(), os.read(fd, 1))) or True)
for b in b"abc": put(bytes([b]))      # burst of three
GLib.timeout_add(150, lambda: put(b"d") or False)  # later, alone: must go out immediately
t_d = []
GLib.timeout_add(150, lambda: t_d.append(time.monotonic()) or False)
GLib.timeout_add(300, r.loop.quit); r.loop.run()
data = b"".join(x for _, x in got); gaps = [b[0] - a[0] for a, b in zip(got, got[1:3])]
assert data == b"abcd", data
assert all(g >= 0.019 for g in gaps), gaps
assert got[3][0] - t_d[0] < 0.01, got[3][0] - t_d[0]

# full socket: fill a pipe, then a command must survive (sent once there is room) and telemetry must drop
rd2, wr2 = os.pipe()
os.set_blocking(wr2, False)
try:
    while True:
        os.write(wr2, b"x" * 4096)
except BlockingIOError:
    pass
class Fd2:
    def take(self): return wr2
class Char2:
    def AcquireWrite(self, _o): return (Fd2(), 23)
r.iface = lambda *_: Char2()
cmd = r.socket_writer("/x/dev_N/cmd")
tel = r.socket_writer("/x/dev_N/tel", drop_when_full=True)
cmd(b"C"); tel(b"T")
def drain():
    os.set_blocking(rd2, False)
    try:
        while os.read(rd2, 65536):
            pass
    except BlockingIOError:
        pass
    return False
GLib.timeout_add(50, drain)
GLib.timeout_add(150, r.loop.quit); r.loop.run()
os.set_blocking(rd2, False)
tail = b""
try:
    tail = os.read(rd2, 65536)
except BlockingIOError:
    pass
assert b"C" in tail and b"T" not in tail, tail[-10:]
print("ok", data, ["%.1f ms" % (g * 1e3) for g in gaps], "full socket: command kept, telemetry dropped")
