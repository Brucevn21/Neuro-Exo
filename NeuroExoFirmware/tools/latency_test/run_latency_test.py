#!/usr/bin/env python3
"""End-to-end response time: laptop -BLE-> BeagleBone -BLE-> Nano -I2C-> Teensy -> motor, and back.

The laptop's USB adapter (--adapter, picked by address) is a BLE peripheral; the BBB connects to it and to the Nano as
central (its radio can't advertise while connected). Commands go out as notifications, and
telemetry comes back as writes; see bbb_relay.py.

Move to --low deg, then each trial sends one Neutral/Slow move, alternating --angle and --low.
"Motion" is the first time the Teensy's rounded angle moves 1 deg toward the target. The Teensy
puts lround(encDeg) in the telemetry frame, so it is the same event in both streams:
  motion_ms  send -> the Teensy USB serial JOINT line shows the motion (Teensy sees it)
  return_ms  send -> BLE telemetry showing the motion reaches the laptop
  back_ms    return_ms - motion_ms (telemetry path Teensy -> I2C -> Nano -> BLE -> BBB -> BLE -> laptop)
Everything is on the laptop's monotonic clock. JOINT lines stream every 20 ms, so motion_ms can
be up to 20 ms late, which makes back_ms up to 20 ms short.

Needs system python3 with dbus + gi, key-based ssh to the BBB (ssh-copy-id debian@192.168.7.2);
the sudo password is sent on stdin. Close the arm app/visualizer first (they hold the Nano's BLE link).
--serial-log FILE records Nano/Teensy serial and every frame sent/received, on the laptop clock.
Usage: python3 run_latency_test.py [--trials 20] [--low 5] [--angle 15] [--serial-log log.txt]
"""
import argparse, csv, math, os, statistics, subprocess, sys, threading, time
from pathlib import Path

import dbus, dbus.mainloop.glib, dbus.service
from gi.repository import GLib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "arm_app"))
from protocol import STOP_FRAME, Command, Mode, Telemetry  # noqa: E402

SVC = "4e450001-0000-1000-8000-00805f9b34fb"
UP_CMD, UP_TEL = "4e450002-0000-1000-8000-00805f9b34fb", "4e450003-0000-1000-8000-00805f9b34fb"  # must match bbb_relay.py
# fixed handles: the bonded BBB caches this GATT table, and BlueZ otherwise picks new handles on every run
SVC_HANDLE = 0x0200
PROPS, CHAR, APP = "org.freedesktop.DBus.Properties", "org.bluez.GattCharacteristic1", "/neuroexo"
latest = {}  # "tel": newest BLE Telemetry, "teensy": newest Teensy serial angle (deg)
log_file, T_START = None, time.monotonic()


def log(src, text):
    if log_file:
        log_file.write("%9.3f %-6s %s\n" % (time.monotonic() - T_START, src, text)); log_file.flush()


def lround(x):  # C lroundf (half away from zero), as the Teensy rounds telemetry angles
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def serial_log(src, port):
    subprocess.run(["stty", "-F", port, "115200", "raw", "-echo"], check=False)
    while True:
        try:
            with open(port, "rb", buffering=0) as f:  # plain reads: pyserial dropped most Teensy lines
                buf = b""
                while chunk := f.read(4096):
                    buf += chunk
                    *lines, buf = buf.split(b"\n")
                    for line in lines:
                        text = line.decode(errors="replace").strip()
                        if "Stop received from host" in text:
                            latest["nano_stops"] = latest.get("nano_stops", 0) + 1
                        if "Command received" in text:
                            latest["rx_t"] = time.monotonic()
                        elif "SOFTWARE STOP" in text or "aborted" in text:
                            latest["faults"] = latest.get("faults", 0) + 1
                        if text.startswith("JOINT,"):
                            try:
                                latest["teensy"] = float(text.split(",")[1])
                            except (IndexError, ValueError):
                                pass  # partial line from opening mid-stream
                        if text:
                            log(src, text)
        except OSError:
            time.sleep(0.5)  # board re-enumerated: reopen


# --- laptop GATT peripheral (BlueZ D-Bus API) ---
class Char(dbus.service.Object):
    def __init__(self, bus, path, uuid, flags, handle, on_write=None):
        self.path, self.on_write = path, on_write
        self.props = {"UUID": uuid, "Service": dbus.ObjectPath(APP + "/svc"), "Flags": dbus.Array(flags, signature="s"),
                      "Handle": dbus.UInt16(handle)}
        super().__init__(bus, path)

    @dbus.service.method(CHAR, in_signature="aya{sv}")
    def WriteValue(self, value, _options):
        self.on_write(bytes(value))

    @dbus.service.method(CHAR)
    def StartNotify(self):
        log("BLE", "BBB subscribed to commands")

    @dbus.service.method(CHAR)
    def StopNotify(self):
        pass

    @dbus.service.signal(PROPS, signature="sa{sv}as")
    def PropertiesChanged(self, interface, changed, invalidated):
        pass

    def notify(self, frame):
        self.PropertiesChanged(CHAR, {"Value": dbus.Array(frame, signature="y")}, [])


class App(dbus.service.Object):
    def __init__(self, bus, chars):
        self.chars = chars
        super().__init__(bus, APP)

    @dbus.service.method("org.freedesktop.DBus.ObjectManager", out_signature="a{oa{sa{sv}}}")
    def GetManagedObjects(self):
        objs = {dbus.ObjectPath(APP + "/svc"): {"org.bluez.GattService1": {"UUID": SVC, "Primary": True, "Handle": dbus.UInt16(SVC_HANDLE)}}}
        objs.update({dbus.ObjectPath(c.path): {CHAR: c.props} for c in self.chars})
        return objs


class Adv(dbus.service.Object):
    @dbus.service.method(PROPS, in_signature="s", out_signature="a{sv}")
    def GetAll(self, _interface):
        # short interval: at BlueZ's default the BBB caught ~1 advert per 5 s and its connect never completed
        return {"Type": "peripheral", "ServiceUUIDs": dbus.Array([SVC], signature="s"),
                "MinInterval": dbus.UInt32(20), "MaxInterval": dbus.UInt32(30)}

    @dbus.service.method("org.bluez.LEAdvertisement1")
    def Release(self):
        pass


def on_telemetry(raw):
    try:
        latest["tel"] = Telemetry.decode(raw)
        latest["tel_t"] = time.monotonic()
        log("TEL", "%s %s" % (raw.hex(), latest["tel"]))
    except ValueError:
        pass  # not a telemetry frame


def start_peripheral(address, tel_write):
    """Register the GATT service + advertisement on the adapter with this address; return send(frame)."""
    dbus.mainloop.glib.threads_init()  # the loop runs in its own thread
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    objs = dbus.Interface(bus.get_object("org.bluez", "/"), "org.freedesktop.DBus.ObjectManager").GetManagedObjects()
    path = next((p for p, i in objs.items() if str(i.get("org.bluez.Adapter1", {}).get("Address", "")).upper() == address.upper()), None)
    if not path:  # hciN numbering changes across reboots, so the adapter is picked by address
        sys.exit("no Bluetooth adapter with address %s (is the USB dongle plugged in?)" % address)
    adapter = bus.get_object("org.bluez", path)
    dbus.Interface(adapter, PROPS).Set("org.bluez.Adapter1", "Powered", True)
    cmd = Char(bus, APP + "/svc/cmd", UP_CMD, ["notify"], SVC_HANDLE + 2)
    # BlueZ 5.50 (BBB) ignores WriteValue's "type" and uses a Write Request whenever "write" is allowed,
    # so the flags decide how telemetry is sent
    flags = ["write"] if tel_write == "request" else ["write-without-response"]
    tel = Char(bus, APP + "/svc/tel", UP_TEL, flags, SVC_HANDLE + 5, on_telemetry)
    app, adv = App(bus, [cmd, tel]), Adv(bus, APP + "/adv")
    failed = lambda what: lambda e: (print("%s failed: %s" % (what, e), flush=True), os._exit(1))  # noqa: E731  (sys.exit only ends the loop thread)
    dbus.Interface(adapter, "org.bluez.GattManager1").RegisterApplication(
        app, {}, reply_handler=lambda: None, error_handler=failed("RegisterApplication"))
    dbus.Interface(adapter, "org.bluez.LEAdvertisingManager1").RegisterAdvertisement(
        adv, {}, reply_handler=lambda: None, error_handler=failed("RegisterAdvertisement"))
    threading.Thread(target=GLib.MainLoop().run, daemon=True).start()

    def send(frame):
        log("SEND", frame.hex())
        GLib.idle_add(cmd.notify, frame)  # D-Bus objects belong to the main loop thread
    return send


def wait_until(cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return time.monotonic()
        time.sleep(0.001)


def main(args):
    laptop_mac = args.adapter.upper()
    send = start_peripheral(laptop_mac, args.tel_write)
    subprocess.run(["scp", "-q", str(Path(__file__).with_name("bbb_relay.py")), args.bbb + ":"], check=True)
    relay = subprocess.Popen(["ssh", "-q", args.bbb, "sudo -S -p '' python3 -u ~/bbb_relay.py %s %s %s" % (args.nano_mac, laptop_mac, args.relay_args)],
                             stdout=subprocess.PIPE, stdin=subprocess.PIPE, text=True)
    relay.stdin.write(args.bbb_password + "\n"); relay.stdin.flush()
    ready = threading.Event()

    errors = []

    def relay_log():
        for line in relay.stdout:
            if "ERR," in line:
                errors.append(line)
                if "dropped, relay exiting" in line:
                    print(line.strip(), flush=True)
                    os._exit(2)  # the run is over; finally/cleanup would wait on a dead link
            ready.set() if " READY " in line else print(line.strip(), flush=True)
        if not finished.is_set():
            print("BBB relay exited mid-run (killed or crashed); send a Stop from a working link", flush=True)
            os._exit(2)
    finished = threading.Event()
    threading.Thread(target=relay_log, daemon=True).start()
    try:
        if not ready.wait(150):  # includes the ~10-20 s stack reset
            sys.exit("BBB relay did not connect to both the Nano and the laptop (see ERR line above)")
        # no wait on StartNotify: for the bonded BBB, bluetoothd may not call it; the Stop -> telemetry check below proves the path
        send(STOP_FRAME)
        if not wait_until(lambda: "tel" in latest and "teensy" in latest, 10):
            sys.exit("no telemetry: BLE through the BBB=%s, Teensy serial=%s" % ("tel" in latest, "teensy" in latest))
        near = lambda deg: abs(latest["tel"].angle - deg) < 1.5  # noqa: E731
        for _ in range(5):  # get to the start angle; a fault here just means Stop and try again
            send(STOP_FRAME)
            time.sleep(0.3)
            send(Command(Mode.NEUTRAL, args.speed, args.low).encode())
            if wait_until(lambda: near(args.low), 15):
                break
        else:
            sys.exit("could not reach the start angle of %d deg (see --serial-log)" % args.low)
        if args.burst_test:
            burst_test(send, args.burst_test)
            return
        rows = []
        for n in range(1, args.trials + 1):
            if time.monotonic() - latest["tel_t"] > 2:  # don't trust the relay alone to notice a dead link
                print("no telemetry for %.1f s: a BLE link is down, aborting after %d trials" % (
                    time.monotonic() - latest["tel_t"], n - 1), flush=True)
                break
            send(STOP_FRAME)  # clears any latched fault from the previous move
            time.sleep(1)
            target = args.angle if n % 2 else args.low
            ble0, teensy0 = latest["tel"].angle, lround(latest["teensy"])
            sign = 1 if target > teensy0 else -1
            t0 = time.monotonic()
            send(Command(Mode.NEUTRAL, args.speed, target).encode())
            t_motion = t_return = None
            while (t_motion is None or t_return is None) and time.monotonic() < t0 + 10:
                if t_motion is None and (lround(latest["teensy"]) - teensy0) * sign >= 1:
                    t_motion = time.monotonic()
                if t_return is None and (latest["tel"].angle - ble0) * sign >= 1:
                    t_return = time.monotonic()
                time.sleep(0.0005)
            ms = lambda t: None if t is None else round((t - t0) * 1e3, 1)  # noqa: E731
            back = None if None in (t_motion, t_return) else round((t_return - t_motion) * 1e3, 1)
            rx = latest.get("rx_t", 0)
            rows.append({"trial": n, "target": target, "rx_ms": ms(rx) if rx > t0 else None,
                         "motion_ms": ms(t_motion), "return_ms": ms(t_return), "back_ms": back})
            print(rows[-1], flush=True)
            wait_until(lambda: near(target), 15)  # let the move finish
        send(STOP_FRAME)
        time.sleep(0.2)
        report(rows, args.out)
        print("stability: relay ERR lines=%d, Teensy safety stops/aborts=%d, trials missing a time=%d" % (
            len(errors), latest.get("faults", 0), sum(None in r.values() for r in rows)))
    finally:
        finished.set()
        relay.terminate()
        subprocess.run(["ssh", "-q", args.bbb, "sudo -S pkill -f '[b]bb_relay.py'"], input=args.bbb_password + "\n",
                       text=True, capture_output=True)


def burst_test(send, pairs):
    """Command integrity: back-to-back Stop pairs (harmless) must all reach the Nano (needs --serial-log)."""
    time.sleep(1)
    before = latest.get("nano_stops", 0)
    for _ in range(pairs):
        send(STOP_FRAME); send(STOP_FRAME)
        time.sleep(0.5)
    time.sleep(2)
    got = latest.get("nano_stops", 0) - before
    print("burst test: %d Stops sent back-to-back in pairs, %d reached the Nano%s" % (
        2 * pairs, got, "" if got == 2 * pairs else "  <-- LOST %d" % (2 * pairs - got)), flush=True)


def report(rows, out):
    keys = ["rx_ms", "motion_ms", "return_ms", "back_ms"]
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, ["trial", "target"] + keys); w.writeheader(); w.writerows(rows)
    for key in keys:
        v = sorted(r[key] for r in rows if r[key] is not None)
        print("%-10s n=%d" % (key, len(v)) + (" min=%.1f mean=%.1f median=%.1f p95=%.1f max=%.1f" % (
            v[0], statistics.mean(v), statistics.median(v), v[min(len(v) - 1, int(0.95 * len(v)))], v[-1]) if v else ""))
    print("per-trial CSV:", out)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--adapter", default="CC:BA:BD:CA:FC:B0", help="address of the laptop adapter to advertise on (TP-Link UB500 USB dongle, bonded with the BBB)")
    p.add_argument("--nano-mac", default="28:24:95:56:16:F3")
    p.add_argument("--bbb", default="debian@192.168.7.2")
    p.add_argument("--bbb-password", default="temppwd")
    p.add_argument("--trials", type=int, default=20)
    p.add_argument("--low", type=int, default=5, help="start/low target; >0 because the Teensy angle stop trips at 0 deg")
    p.add_argument("--angle", type=int, default=15, help="high target; trials alternate this and --low")
    p.add_argument("--speed", type=int, default=0, help="Neutral speed setting: 0 Slow (3 deg/s), 1 Medium, 2 High (15 deg/s)")
    p.add_argument("--tel-write", default="command", choices=("command", "request"),
                   help="telemetry BBB -> laptop as write without response (command) or with response (request)")
    p.add_argument("--relay-args", default="", help="extra bbb_relay.py flags, e.g. '--interval 6-6 --tel-write request'")
    p.add_argument("--burst-test", type=int, metavar="PAIRS", help="instead of trials, check command integrity with back-to-back Stop pairs")
    p.add_argument("--serial-log", help="write timestamped Nano/Teensy serial + sent/received frames here")
    p.add_argument("--nano-port", default="/dev/serial/by-id/usb-Arduino_Nano_33_BLE_37872824955616F3-if00")
    p.add_argument("--teensy-port", default="/dev/serial/by-id/usb-Teensyduino_Teensy_MIDI_16884530-if00")
    p.add_argument("--out", default="latency_results.csv")
    args = p.parse_args()
    assert lround(2.5) == 3 and lround(-2.5) == -3 and lround(2.49) == 2  # must match C lroundf
    if args.serial_log:
        log_file = open(args.serial_log, "w")
        threading.Thread(target=serial_log, args=("NANO", args.nano_port), daemon=True).start()
    threading.Thread(target=serial_log, args=("TEENSY", args.teensy_port), daemon=True).start()  # always: motion timing
    main(args)
