#!/usr/bin/env python3
"""BeagleBone relay: laptop <-BLE-> BBB <-BLE-> Nano. The BBB is central on both links.

The BBB's TI radio can't advertise while it is connected to the Nano, so the laptop is the
peripheral: it notifies command frames on UP_CMD, which go to the Nano's command characteristic
(2A56, write without response); each Nano telemetry notification (2A57) is written to the
laptop's UP_TEL (write without response). Frames are forwarded unchanged, through AcquireNotify/
AcquireWrite sockets (no D-Bus call per frame). On start it resets the BBB's Bluetooth stack, and once
both links are up it sets both to 10 ms (see docs/tools/LATENCY_TEST.md, "Tuning").
Needs python3-dbus and python3-gi (apt on Debian BBB), BlueZ, root. Run with `python3 -u`.
Usage: python3 -u bbb_relay.py NANO_MAC LAPTOP_MAC [--laptop-interval N] [--nano-interval N] [--dbus]
"""
import argparse, os, re, signal, subprocess, sys, time
import dbus, dbus.mainloop.glib
from gi.repository import GLib

ap = argparse.ArgumentParser()
ap.add_argument("nano_mac")
ap.add_argument("laptop_mac")
# 8 x 1.25 = 10 ms on both links: 7.5 ms was faster but stalled/dropped in 2 of 4 runs on the TI radio.
# 0 leaves a link as negotiated (laptop: stored 24-40 = 50 ms; Nano: asks 6-12, TI picks 11 = 13.75 ms).
ap.add_argument("--laptop-interval", type=int, default=8, help="laptop link interval, 1.25 ms units (default 8 = 10 ms)")
ap.add_argument("--nano-interval", type=int, default=8, help="Nano link interval, 1.25 ms units (default 8 = 10 ms)")
ap.add_argument("--dbus", action="store_true",
                help="old path, for reproducing the baseline: a D-Bus signal/WriteValue per frame instead of "
                     "AcquireNotify/AcquireWrite fds (slower, and Write Requests to the Nano sometimes hang)")
ap.add_argument("--seq-log", help="comm test: append 'time seq' for every Nano telemetry frame to this file "
                "(sequence-test firmware puts a 32-bit counter in the angle/current fields)")
ap.add_argument("--stdin-commands", action="store_true",
                help="comm test: also send 'CMD <hex frame>' lines from stdin to the Nano (commands that start on the BBB)")
ap.add_argument("--hci", default="hci0")
ARGS = ap.parse_args()
NANO_MAC, LAPTOP_MAC = ARGS.nano_mac.upper(), ARGS.laptop_mac.upper()
ADAPTER = "/org/bluez/" + ARGS.hci
CMD, TEL = "00002a56-0000-1000-8000-00805f9b34fb", "00002a57-0000-1000-8000-00805f9b34fb"
UP_CMD, UP_TEL = "4e450002-0000-1000-8000-00805f9b34fb", "4e450003-0000-1000-8000-00805f9b34fb"  # must match run_latency_test.py
PROPS, CHAR, DEV = "org.freedesktop.DBus.Properties", "org.bluez.GattCharacteristic1", "org.bluez.Device1"

dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
_print, T0 = print, time.monotonic()
print = lambda *a, **k: _print("%6.1f" % (time.monotonic() - T0), *a, **k)  # progress lines with elapsed s
bus = dbus.SystemBus()
loop = GLib.MainLoop()


def iface(path, name):
    return dbus.Interface(bus.get_object("org.bluez", path), name)


def dev_path(mac):
    return ADAPTER + "/dev_" + mac.replace(":", "_")


def connect(mac, need):
    print("connecting", mac, flush=True)
    objs = iface("/", "org.freedesktop.DBus.ObjectManager").GetManagedObjects()
    dev = dev_path(mac)

    def le_scan():
        try:
            iface(ADAPTER, "org.bluez.Adapter1").SetDiscoveryFilter({"Transport": "le"})
            iface(ADAPTER, "org.bluez.Adapter1").StartDiscovery()
        except dbus.DBusException:
            pass  # a scan is already running
    if dev not in objs:  # not known yet: scan until BlueZ creates the device object
        le_scan()
    for _ in range(30):
        try:
            iface(dev, DEV).Connect()
            break
        except dbus.DBusException as e:
            # BlueZ auto-reconnects a bonded LE peer; Connect() on a dual-mode device whose LE link is
            # already up tries BR/EDR instead and fails ("Protocol not available"), so take the LE link
            if e.get_dbus_name().endswith("AlreadyConnected") or iface(dev, PROPS).Get(DEV, "Connected"):
                break
            print("retry", mac, e.get_dbus_name(), e.get_dbus_message(), flush=True)
            le_scan()
            time.sleep(1)  # not discovered yet / peer busy
    else:
        sys.exit("ERR,could not connect to " + mac)
    while not iface(dev, PROPS).Get(DEV, "ServicesResolved"):
        time.sleep(0.1)
    chars = {}
    for path, i in iface("/", "org.freedesktop.DBus.ObjectManager").GetManagedObjects().items():
        if CHAR in i and str(path).startswith(dev + "/"):
            chars[str(i[CHAR]["UUID"]).lower()] = str(path)
    if not all(u in chars for u in need):
        sys.exit("ERR,characteristics %s not found on %s" % (need, mac))
    print("connected", mac, flush=True)
    return chars


def writer(path, latest_only):
    """Queue writes: BlueZ allows one pending write per characteristic. latest_only drops stale frames.
    BlueZ 5.50 ignores the "type" option: it sends a Write Request (acked, so one frame in flight) whenever
    the characteristic allows "write", and a Write Command otherwise."""
    char, pending = iface(path, CHAR), []

    def done(*_):
        pending.pop(0)
        if pending:
            go()

    def go():
        char.WriteValue(dbus.Array(pending[0], signature="y"), {"type": "command"}, reply_handler=done,
                        error_handler=lambda e: (print("ERR,%s %s" % (path.rsplit("/dev_", 1)[1], e), flush=True), done()))

    def put(frame):
        if latest_only and len(pending) > 1:
            pending[-1] = frame
            return
        pending.append(frame)
        if len(pending) == 1:
            go()
    return put


def socket_writer(path, min_gap_s=0.0, drop_when_full=False):
    """Write Command through an AcquireWrite fd: no D-Bus round trip and no ATT ack to wait for.
    min_gap_s spaces frames into separate connection events, for Nano firmware that still polls written().
    The fd is non-blocking: a blocking write on a stalled link froze the whole relay, so link drops went
    unreported. When the socket is full, drop_when_full drops the frame (telemetry: a fresher one follows);
    otherwise the frame stays queued and is retried (commands are never dropped)."""
    fd = iface(path, CHAR).AcquireWrite({})[0].take()
    os.set_blocking(fd, False)
    queue, last = [], [0.0]

    def flush():
        wait = last[0] + min_gap_s - time.monotonic()
        if wait > 0:
            GLib.timeout_add(int(wait * 1000) + 1, flush)
            return False
        try:
            os.write(fd, queue[0])
            queue.pop(0)
            last[0] = time.monotonic()
        except BlockingIOError:
            if drop_when_full:
                queue.pop(0)
            else:
                GLib.timeout_add(5, flush)
                return False
        except OSError as e:
            queue.pop(0)
            print("ERR,%s %s" % (path.rsplit("/dev_", 1)[1], e), flush=True)
        if queue:
            GLib.timeout_add(int(min_gap_s * 1000) + 1, flush)
        return False

    def put(frame):
        queue.append(frame)
        if len(queue) == 1:
            flush()
    return put


def socket_on_value(path, handler):
    fd, mtu = iface(path, CHAR).AcquireNotify({})
    fd = fd.take()

    def readable(_fd, cond):
        if cond & (GLib.IO_HUP | GLib.IO_ERR):
            print("ERR,%s notify fd closed" % path.rsplit("/dev_", 1)[1], flush=True)
            return False
        handler(os.read(fd, mtu))
        return True
    GLib.io_add_watch(fd, GLib.IO_IN | GLib.IO_HUP | GLib.IO_ERR, readable)
    print("subscribed (fd)", path, flush=True)


def on_value(path, handler):
    bus.add_signal_receiver(lambda _i, props, _inv: "Value" in props and handler(bytes(props["Value"])),
                            "PropertiesChanged", PROPS, "org.bluez", path)
    iface(path, CHAR).StartNotify(timeout=60)
    print("subscribed", path, flush=True)


def set_interval(mac, units):
    """LE Connection Update on a live link. Bonded peers carry stored [ConnectionParameters] (24-40 for the
    laptop) that override the debugfs defaults, so the link has to be updated after it is up."""
    con = subprocess.run(["hcitool", "-i", ARGS.hci, "con"], capture_output=True, text=True).stdout
    m = re.search(mac + r" handle (\d+)", con)
    if not m:
        sys.exit("ERR,no link to %s for the interval update" % mac)
    r = subprocess.run(["hcitool", "-i", ARGS.hci, "lecup", "--handle", m.group(1), "--min", str(units),
                        "--max", str(units), "--latency", "0", "--timeout", "100"], capture_output=True, text=True)
    print("interval %s -> %.2f ms%s" % (mac, units * 1.25, (" FAILED: " + r.stderr.strip()) if r.returncode else ""), flush=True)


def disconnect_all(*_):
    """BlueZ keeps links up after this process dies; a stale laptop link points at the last run's GATT app."""
    for mac in (LAPTOP_MAC, NANO_MAC):
        try:
            iface(dev_path(mac), DEV).Disconnect(timeout=3)  # a wedged chip may never answer
        except dbus.DBusException:
            pass
    loop.quit()


def reset_stack():
    """Start clean. After a failed run BlueZ 5.50 can keep links stuck closing, a hung write, or a stale
    AcquireNotify ("Notify acquired"), and the TI chip can refuse to power on ("Failed to set mode").
    Restarting bb-wl18xx-bluetooth pulses the chip's BT enable pin and reloads its firmware; restarting
    bluetoothd clears its state. Bonds stay on disk. Takes ~10 s."""
    subprocess.run(["systemctl", "stop", "bluetooth"], check=True)
    up = lambda: b"UP RUNNING" in subprocess.run(["hciconfig", ARGS.hci], capture_output=True).stdout  # noqa: E731
    for _ in range(3):  # the firmware load sometimes ends "Initialization timed out" with no hci device
        subprocess.run(["systemctl", "restart", "bb-wl18xx-bluetooth"], check=True)  # blocks until hciattach is done
        if any(up() or time.sleep(0.1) for _ in range(30)):
            break
        print("chip init failed, retrying", flush=True)
    else:
        sys.exit("ERR,%s did not come back after 3 chip resets" % ARGS.hci)
    subprocess.run(["systemctl", "start", "bluetooth"], check=True)
    end, last = time.monotonic() + 20, None
    while time.monotonic() < end:
        try:  # bluetoothd usually powers it on itself; a Set while it does that fails, so check first
            props = iface(ADAPTER, PROPS)
            if props.Get("org.bluez.Adapter1", "Powered", timeout=3):
                break
            props.Set("org.bluez.Adapter1", "Powered", True, timeout=3)
        except dbus.DBusException as e:
            last = e.get_dbus_name()  # bluetoothd still starting
        time.sleep(0.2)
    else:
        sys.exit("ERR,adapter did not power on after the stack reset (%s)" % last)
    print("stack reset", flush=True)


def watch_link(mac):
    """Exit when a link drops (no reconnect yet): relaying nothing silently is worse. The Nano firmware
    already sends a Stop to the Teensy when its link drops."""
    def changed(_i, props, _inv):
        if "Connected" in props and not props["Connected"]:  # a dbus.Boolean, never the False singleton
            print("ERR,link to %s dropped, relay exiting" % mac, flush=True)
            disconnect_all()
    bus.add_signal_receiver(changed, "PropertiesChanged", PROPS, "org.bluez", dev_path(mac))


def main():
    reset_stack()
    GLib.unix_signal_add(GLib.PRIORITY_HIGH, signal.SIGTERM, disconnect_all)
    laptop = connect(LAPTOP_MAC, (UP_CMD, UP_TEL))
    sockets = not ARGS.dbus
    subscribe = socket_on_value if sockets else on_value
    nano_cmd = []  # filled once the Nano is connected
    subscribe(laptop[UP_CMD], lambda f: nano_cmd and nano_cmd[0](f))
    nano = connect(NANO_MAC, (CMD, TEL))
    try:
        iface(ADAPTER, "org.bluez.Adapter1").StopDiscovery()  # scanning steals radio time from both links
    except dbus.DBusException:
        pass
    tel_out = []  # telemetry path to the laptop, filled below

    last_tel = [time.monotonic()]

    def on_tel(frame):
        last_tel[0] = time.monotonic()
        if seq_log and len(frame) == 12:
            seq_log.write("%.4f %d\n" % (time.monotonic(), int.from_bytes(frame[5:7] + frame[3:5], "big")))
        tel_out[0](frame)
    seq_log = open(ARGS.seq_log, "w", buffering=1) if ARGS.seq_log else None  # line-buffered: complete even if killed
    if sockets:
        # not D-Bus Write Requests: those to the Nano sometimes never complete and wedge bluetoothd
        nano_cmd.append(socket_writer(nano[CMD], min_gap_s=0.02))
        tel_out.append(socket_writer(laptop[UP_TEL], drop_when_full=True))
        subscribe(nano[TEL], on_tel)
    else:
        nano_cmd.append(writer(nano[CMD], latest_only=False))  # never drop a command
        tel_out.append(writer(laptop[UP_TEL], latest_only=True))
        subscribe(nano[TEL], on_tel)
    time.sleep(1)  # let the Nano's own parameter request finish first
    # one link at a time, Nano first: the radio places the second link's events around the settled first one
    for mac, units in ((NANO_MAC, ARGS.nano_interval), (LAPTOP_MAC, ARGS.laptop_interval)):
        if units:
            set_interval(mac, units)
            time.sleep(1)
    watch_link(LAPTOP_MAC)
    watch_link(NANO_MAC)

    def telemetry_watchdog():
        # the Nano streams telemetry nonstop; silence means the link is gone even if BlueZ never reports a
        # disconnect (seen when the TI chip wedges)
        if time.monotonic() - last_tel[0] > 2:
            print("ERR,no Nano telemetry for 2 s: link to %s dropped, relay exiting" % NANO_MAC, flush=True)
            disconnect_all()
            return False
        return True
    last_tel[0] = time.monotonic()
    GLib.timeout_add(500, telemetry_watchdog)
    if ARGS.stdin_commands:
        def stdin_line(_fd, _cond):
            line = sys.stdin.readline()
            if not line:
                return False
            if line.startswith("CMD "):
                frame = bytes.fromhex(line[4:].strip())
                nano_cmd[0](frame)
                print("SENT %s" % frame.hex(), flush=True)
            return True
        GLib.io_add_watch(sys.stdin, GLib.IO_IN | GLib.IO_HUP, stdin_line)
    print("READY nano=%s laptop=%s" % (NANO_MAC, LAPTOP_MAC), flush=True)
    try:
        loop.run()
    finally:
        if seq_log:
            seq_log.close()


if __name__ == "__main__":
    main()
