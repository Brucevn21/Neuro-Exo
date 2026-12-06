#!/usr/bin/env python3
"""Full-circle BLE test: Nano -> BeagleBone (50 Hz telemetry), one command
BeagleBone -> Nano, then BeagleBone -> this laptop (a fake device) at stepped
rates to find the maximum rate with under 1 % loss.

Needs: Nano flashed with BLE_LOOP_TEST=1, att_test built in ~/ble_loop_test on
the BeagleBone, passwordless sudo there, and laptop Bluetooth powered on.
Usage:  BBB_SSH="ssh debian@192.168.7.2" python3 run_loop_test.py
"""
import os, re, shlex, subprocess, sys, threading, time
import dbus, dbus.service, dbus.mainloop.glib, serial
from gi.repository import GLib

NANO_MAC = os.environ.get("NANO_MAC", "28:24:95:56:16:F3")
NANO_PORT = os.environ.get("NANO_PORT", "/dev/ttyACM0")
BBB_SSH = shlex.split(os.environ.get("BBB_SSH", "ssh debian@192.168.7.2"))
TELEMETRY_FRAMES = 3000                       # must match LOOP_TEST_FRAMES in the Nano firmware
COMMAND = "02 10 04 05 01 00 00 34 03"        # Home, Medium speed
RATES = [int(r) for r in os.environ.get("RATES", "50,100,200,300,400,500,600,0").split(",")]  # Hz; 0 = flat out
FAIL_LOSS = float(os.environ.get("FAIL_LOSS", "100"))  # stop the sweep at the first step with this much loss
ADAPTER = os.environ.get("ADAPTER", "hci0")  # laptop adapter that plays the fake device
SWEEP = os.environ.get("SWEEP")  # "from:to:sec" -> leg 3 is a 1 Hz-step write-with-response sweep
MIN_PACKETS = 100  # each step lasts long enough to send at least this many packets
STEP_S = 5
MAX_LOSS = 1.0
LEGS = os.environ.get("LEGS", "123")              # e.g. LEGS=3 runs only leg 3
WITH_RESPONSE = os.environ.get("LEG3_WRITE") == "response"  # leg 3: write with response
ATT = "sudo -n ~/ble_loop_test/att_test"
# Written twice so min <= max holds whichever way the values move.
SET_INTERVAL = ("sudo -n sh -c 'cd /sys/kernel/debug/bluetooth/hci0 && for i in 1 2; do "
                "echo %d > conn_min_interval 2>/dev/null; echo %d > conn_max_interval 2>/dev/null; done; "
                "echo min=$(cat conn_min_interval) max=$(cat conn_max_interval) units of 1.25 ms'")


def crc8(data):
    crc = 0
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = ((crc << 1) ^ (0x07 if crc & 0x80 else 0)) & 0xFF
    return crc


def bbb(cmd):
    try:
        out = subprocess.run(BBB_SSH + [cmd], capture_output=True, text=True, timeout=200)
    except subprocess.TimeoutExpired:
        subprocess.run(BBB_SSH + ["sudo -n pkill att_test"], capture_output=True, timeout=30)
        return "timed out"
    lines = [l for l in (out.stdout + out.stderr).splitlines()
             if l.strip() and not l.startswith(("Debian", "BeagleBoard", "Support", "default"))]
    return "\n".join(lines)


def heading(text):
    print("\n" + "=" * 78 + "\n  " + text + "\n" + "=" * 78, flush=True)


# ---------- Laptop fake device: BlueZ GATT server with the 180C / 2A56 command characteristic ----------
class Sink:
    seen, bad = set(), 0


class Characteristic(dbus.service.Object):
    PATH = "/neuroexo/fake/service0/char0"

    def __init__(self, bus):
        super().__init__(bus, self.PATH)

    def props(self):
        return {"org.bluez.GattCharacteristic1": {
            "Service": dbus.ObjectPath("/neuroexo/fake/service0"),
            "UUID": "00002a56-0000-1000-8000-00805f9b34fb",
            "Flags": dbus.Array(["write", "write-without-response"], signature="s")}}

    @dbus.service.method("org.bluez.GattCharacteristic1", in_signature="aya{sv}")
    def WriteValue(self, value, _options):
        f = bytes(value)
        if len(f) == 9 and f[0] == 2 and f[1] == 0x10 and f[8] == 3 and crc8(f[1:7]) == f[7]:
            Sink.seen.add(int.from_bytes(f[5:7], "big"))
        else:
            Sink.bad += 1


class App(dbus.service.Object):
    def __init__(self, bus):
        super().__init__(bus, "/neuroexo/fake")
        self.char = Characteristic(bus)

    @dbus.service.method("org.freedesktop.DBus.ObjectManager", out_signature="a{oa{sa{sv}}}")
    def GetManagedObjects(self):
        return {dbus.ObjectPath("/neuroexo/fake/service0"): {"org.bluez.GattService1": {
                    "UUID": "0000180c-0000-1000-8000-00805f9b34fb", "Primary": True}},
                dbus.ObjectPath(Characteristic.PATH): self.char.props()}


class Advert(dbus.service.Object):
    PATH = "/neuroexo/fake/adv0"

    def __init__(self, bus):
        super().__init__(bus, self.PATH)

    @dbus.service.method("org.freedesktop.DBus.Properties", in_signature="s", out_signature="a{sv}")
    def GetAll(self, _iface):
        return {"Type": "peripheral", "LocalName": "FakeDevice",
                "ServiceUUIDs": dbus.Array(["180C"], signature="s")}

    @dbus.service.method("org.bluez.LEAdvertisement1")
    def Release(self):
        pass


def start_fake_device():
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    adapter = bus.get_object("org.bluez", "/org/bluez/" + ADAPTER)
    address = dbus.Interface(adapter, "org.freedesktop.DBus.Properties").Get("org.bluez.Adapter1", "Address")
    app, adv = App(bus), Advert(bus)
    ready = threading.Event()
    errors = []

    def fail(e):
        errors.append(e)
        ready.set()

    loop = GLib.MainLoop()
    dbus.Interface(adapter, "org.bluez.GattManager1").RegisterApplication(
        app, {}, reply_handler=lambda: ready.set(), error_handler=fail)
    dbus.Interface(adapter, "org.bluez.LEAdvertisingManager1").RegisterAdvertisement(
        Advert.PATH, {}, reply_handler=lambda: None, error_handler=fail)
    threading.Thread(target=loop.run, daemon=True).start()
    ready.wait(10)
    if errors:
        sys.exit("fake device setup failed: %s" % errors[0])
    return str(address)


# ---------- Nano serial echo ----------
def echo_nano(port):
    with serial.Serial(port, 115200, timeout=0.2) as s:
        while True:
            line = s.readline().decode(errors="replace").strip()
            if line:
                print("    [Nano serial] " + line, flush=True)


def main():
    results = []
    threading.Thread(target=echo_nano, args=(NANO_PORT,), daemon=True).start()
    git = subprocess.run(["git", "log", "-1", "--format=%h %s"], capture_output=True, text=True).stdout.strip()
    branch = subprocess.run(["git", "branch", "--show-current"], capture_output=True, text=True).stdout.strip()
    heading("NeuroExo full-circle BLE communication test")
    print("  Date:        %s" % time.strftime("%Y-%m-%d %H:%M:%S"))
    print("  Code:        branch %s @ %s (+ BLE_LOOP_TEST firmware mode)" % (branch, git))
    print("  Nano 33 BLE: %s (serial %s)" % (NANO_MAC, NANO_PORT))
    print("  BeagleBone:  %s" % bbb("hciconfig hci0 | grep -o 'BD Address: [0-9A-F:]*'"))
    print("  Protocol:    framed packets STX|TYPE|LEN|PAYLOAD|CRC8|ETX (telemetry 12 B, control 9 B)")

    if "1" in LEGS:
        leg1(results)
    if "2" in LEGS:
        leg2(results)
    if "3" in LEGS:
        leg3_sweep(results) if SWEEP else leg3(results)
    heading("SUMMARY")
    for name, value, ok in results:
        print("  %-42s %-30s %s" % (name, value, "PASS" if ok else "FAIL"))
    print("  Overall: %s" % ("PASS" if all(r[2] for r in results) else "FAIL"))
    print()


def leg1(results):
    heading("LEG 1  Nano 33 BLE  ->  BeagleBone   telemetry notifications at 50 Hz")
    out = bbb("%s rx %s %d" % (ATT, NANO_MAC, TELEMETRY_FRAMES))
    print("  [BeagleBone] " + out)
    m = re.search(r"loss_pct=([\d.]+).*rate_hz=([\d.]+)", out)
    ok = bool(m) and float(m.group(1)) < MAX_LOSS
    results.append(("Nano -> BBB  50 Hz telemetry (%d frames)" % TELEMETRY_FRAMES,
                    "%s%% loss @ %s Hz" % (m.group(1), m.group(2)) if m else "no result", ok))
    time.sleep(1)


def leg2(results):
    heading("LEG 2  BeagleBone  ->  Nano 33 BLE   one control packet (write with response)")
    print("  [BeagleBone] sending %s  (Home, Medium speed)" % COMMAND)
    out = bbb("%s cmd %s %s" % (ATT, NANO_MAC, shlex.quote(COMMAND)))
    print("  [BeagleBone] " + out)
    time.sleep(1)  # Nano serial lines above confirm the frame was decoded
    results.append(("BBB -> Nano  1 control packet", "ACK received" if "ACK" in out else "no ACK", "ACK" in out))


def leg3(results):
    kind = "write-with-response" if WITH_RESPONSE else "write-without-response"
    heading("LEG 3  BeagleBone  ->  laptop fake device   %s rate sweep" % kind)
    laptop = start_fake_device()
    print("  [Laptop] fake device %s advertising service 180C / characteristic 2A56" % laptop)
    print("  [BeagleBone] connection interval set to 7.5 ms: " +
          bbb(SET_INTERVAL % (6, 6)))
    print("\n  %-10s %8s %12s %9s %9s %8s  %-17s %s%s" % (
        "requested", "sent", "achieved Hz", "received", "lost", "loss %", "reliable?", "link retries",
        "  ACKs" if WITH_RESPONSE else ""))
    best = None
    for rate in RATES:
        # The laptop's combo Wi-Fi/BT adapter sometimes drops the link during setup or mid-run;
        # such a run is retried (and counted) rather than scored as packet loss.
        for attempt in range(3):
            Sink.seen, Sink.bad = set(), 0
            secs = max(STEP_S, MIN_PACKETS / rate) if rate else STEP_S
            out = bbb("%s %s %s %d %g" % (ATT, "txr" if WITH_RESPONSE else "tx", laptop, rate, secs))
            m = re.search(r"sent=(\d+) elapsed_s=([\d.]+) achieved_hz=([\d.]+)", out)
            if m:
                break
            time.sleep(2)
        if not m:
            print("  %-10s  link failed 3 times: %s" % (rate or "max", out.splitlines()[-1] if out else "?"))
            continue
        time.sleep(0.5)
        sent, hz = int(m.group(1)), float(m.group(3))
        got = len({s for s in Sink.seen if 1 <= s <= sent})
        loss = 100.0 * (sent - got) / sent
        good = loss < MAX_LOSS and (rate == 0 or hz >= 0.98 * rate)
        if good and (best is None or hz > best[0]):
            best = (hz, loss, sent)
        acked = re.search(r"acked=(\d+)", out)
        print("  %-10s %8d %12.1f %9d %9d %8.3f  %-17s %-12d%s" % (
            "%d Hz" % rate if rate else "max", sent, hz, got, sent - got, loss,
            "yes" if good else ("NO" if loss >= MAX_LOSS else "rate not reached"), attempt,
            "  " + acked.group(1) if acked else ""), flush=True)
        if loss >= FAIL_LOSS:
            print("  -> stopping sweep: %.3f%% loss at %s is at or above the %g%% failure threshold" % (
                loss, "%d Hz" % rate if rate else "max", FAIL_LOSS))
            break
        time.sleep(1)
    bbb(SET_INTERVAL % (24, 40))  # back to the kernel defaults
    results.append(("BBB -> laptop  max rate, <1%% loss (%s)" % ("w/ resp" if WITH_RESPONSE else "no resp"),
                    "%.1f Hz (%.3f%% loss, %d pkts)" % best if best else "none", best is not None))

def leg3_sweep(results):
    lo, hi, secs, step = (SWEEP.split(":") + ["1"])[:4]
    kind = "write-with-response" if WITH_RESPONSE else "write-without-response"
    heading("LEG 3  BeagleBone  ->  laptop fake device   %s sweep %s-%s Hz, %s Hz steps" % (kind, lo, hi, step))
    laptop = start_fake_device()
    print("  [Laptop] fake device %s advertising service 180C / characteristic 2A56" % laptop)
    if WITH_RESPONSE:
        print("  [BeagleBone] connection interval 7.5 ms; one write in flight at a time (ATT rule);")
        print("               a %s s step per rate; a time slot whose previous write is not yet ACKed is LOST" % secs)
    else:
        print("  [BeagleBone] connection interval 7.5 ms; radio link layer ACKs and retransmits every packet;")
        print("               a %s s step per rate; a time slot whose send would block (queue full) is LOST;" % secs)
        print("               loss = slots not received by the laptop (checked by sequence number)")
    print("\n  %-8s %6s %6s %6s %7s %10s %8s  %s" % ("rate", "slots", "sent", "ACKed" if WITH_RESPONSE else "queued", "missed", "laptop rx", "loss %", "result"))
    rate, seq, last_ok, stop, drops = int(lo), 1, None, None, 0
    while rate <= int(hi) and stop is None and drops < 5:
        proc = subprocess.Popen(BBB_SSH + ["%s sweep %s %d %s %s %g %d %s %s" % (ATT, laptop, rate, hi, secs, FAIL_LOSS, seq, step,
                                                                  "r" if WITH_RESPONSE else "nr")],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        for line in proc.stdout:
            m = re.match(r"STEP rate=(\d+) slots=(\d+) sent=(\d+) acked=(\d+) missed=(\d+) first_seq=(\d+) last_seq=(\d+)", line)
            if not m:
                if line.strip() and not line.startswith(("Debian", "BeagleBoard", "Support", "default")):
                    print("  [BeagleBone] " + line.strip())
                continue
            r, slots, sent, acked, missed, first, last = map(int, m.groups())
            time.sleep(0.2)
            got = len({x for x in Sink.seen if first <= x <= last})
            loss = 100.0 * (slots - got) / slots
            verdict = "FAIL (>= %g%%)" % FAIL_LOSS if loss >= FAIL_LOSS else ("ok (<1%)" if loss < MAX_LOSS else "ok")
            print("  %-8s %6d %6d %6d %7d %10d %8.2f  %s" % ("%d Hz" % r, slots, sent, acked, missed, got, loss, verdict), flush=True)
            if loss < MAX_LOSS:
                last_ok = r
            if loss >= FAIL_LOSS:
                stop = (r, loss)
                proc.kill()
                break
            rate, seq = r + int(step), last + 1
        proc.wait()
        if stop is None and rate <= int(hi):
            drops += 1
            print("  [link dropped - reconnecting and resuming at %d Hz]" % rate, flush=True)
            time.sleep(2)
    if stop:
        print("\n  -> %.2f%% loss first reached at %d Hz; highest rate with <1%% loss: %s Hz" % (stop[1], stop[0], last_ok))
    tag = "w/ resp" if WITH_RESPONSE else "no resp"
    results.append(("BBB -> laptop  %s: highest rate <1%% loss" % tag, "%s Hz" % last_ok, last_ok is not None))
    results.append(("BBB -> laptop  %s: first rate >= %g%% loss" % (tag, FAIL_LOSS),
                    "%d Hz (%.2f%% loss)" % stop if stop else "not reached by %s Hz" % hi, True))


if __name__ == "__main__":
    main()
