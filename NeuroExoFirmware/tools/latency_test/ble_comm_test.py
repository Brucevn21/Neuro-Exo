#!/usr/bin/env python3
"""BLE communication tests; reports go to docs/tests/latency/*.md (raw data in tests/data/).

  telemetry  Tests 1 and 3 together. The Nano runs the sequence-test firmware (TELEMETRY_SEQ_TEST=1): 50 Hz
             telemetry frames carrying a 32-bit counter. The BBB relay logs every counter it receives
             (test 1, Nano -> BBB) and forwards the frames; the laptop logs every counter that reaches it
             (test 3, BBB -> laptop). A trial is 1,500 consecutive counters (30 s), so both hops are counted
             on exactly the same frames. Test 3 loss counts only frames the BBB received.
  command    Test 2. Normal firmware. Each trial the BBB sends one Neutral start command (from the relay's
             stdin, so it starts on the BBB); it passes if the Teensy logs "Command received" and the encoder
             moves 0.3 deg toward the target. The arm moves 5 <-> 15 deg.
  report     Rewrite the three docs/tests/latency/*.md reports from tests/data/*.json.

Each run uses one link setting: --links default (laptop link 50 ms, Nano link as negotiated, 13.75 ms) or
--links fast (both 10 ms). Usage: python3 ble_comm_test.py telemetry|command|report [--links default|fast]
"""
import argparse, datetime, json, statistics, subprocess, sys, threading, time
from pathlib import Path

import run_latency_test as rlt
from protocol import STOP_FRAME, Command, Mode  # noqa: E402  (path set up by run_latency_test)

HERE = Path(__file__).resolve().parent
TESTS = HERE.parent.parent / "docs" / "tests" / "latency"  # reports (+ hand-written notes_command.md)
DATA = HERE / "tests" / "data"
LINKS = {"default": "--laptop-interval 0 --nano-interval 0", "fast": "--laptop-interval 8 --nano-interval 8"}
LINK_TEXT = {"default": "default intervals (laptop link 50 ms, Nano link 13.75 ms)", "fast": "optimized (both links 10 ms)"}
FRAMES = 1500       # one telemetry trial: 30 s at 50 Hz
WARMUP = 250        # counters skipped after the stream starts (5 s)
LOSS_LIMIT = 5.0    # % per trial
BBB_SEQ_LOG = "/tmp/ble_seq_log.txt"


def seq_of(frame):  # the sequence firmware puts seq & 0xFFFF in the angle field and seq >> 16 in the current field
    return int.from_bytes(frame[5:7] + frame[3:5], "big")


def start_relay(args, extra):
    subprocess.run(["scp", "-q", str(HERE / "bbb_relay.py"), args.bbb + ":"], check=True)
    cmd = "sudo -S -p '' python3 -u ~/bbb_relay.py %s %s %s %s" % (args.nano_mac, args.adapter, LINKS[args.links], extra)
    relay = subprocess.Popen(["ssh", "-q", args.bbb, cmd], stdout=subprocess.PIPE, stdin=subprocess.PIPE, text=True)
    relay.stdin.write(args.bbb_password + "\n"); relay.stdin.flush()
    ready, sent = threading.Event(), []

    def read():
        for line in relay.stdout:
            if " READY " in line:
                ready.set()
            elif " SENT " in line:
                sent.append(time.monotonic())
            else:
                print(line.rstrip(), flush=True)
    threading.Thread(target=read, daemon=True).start()
    if not ready.wait(150):
        stop_relay(args)
        sys.exit("BBB relay did not connect to both the Nano and the laptop")
    return relay, sent


def stop_relay(args):
    """SIGTERM (the relay drops both links, which can take ~6 s), then wait until it is gone; SIGKILL after 15 s."""
    script = ('pkill -f "[b]bb_relay.py"; i=0; while pgrep -f "[b]bb_relay.py" >/dev/null && [ $i -lt 30 ]; '
              'do sleep 0.5; i=$((i+1)); done; pkill -9 -f "[b]bb_relay.py"; true')
    subprocess.run(["ssh", "-q", args.bbb, "sudo -S sh -c '%s'" % script], input=args.bbb_password + "\n",
                   text=True, capture_output=True)


def telemetry(args):
    laptop = []  # (time, seq) of every frame reaching the laptop in the current segment
    rlt.on_telemetry = lambda raw: len(raw) == 12 and laptop.append((time.monotonic(), seq_of(raw)))
    rlt.start_peripheral(args.adapter, "command")
    trials, drops, seg = [], 0, 0
    while len(trials) < args.trials and drops <= args.max_drops:
        seg += 1
        laptop.clear()
        relay, _ = start_relay(args, "--seq-log " + BBB_SEQ_LOG)
        dropped = False
        try:
            if not rlt.wait_until(lambda: laptop, 10):
                sys.exit("no telemetry reached the laptop: is the Nano running the sequence-test firmware?")
            need = WARMUP + (args.trials - len(trials)) * FRAMES + 100
            t_end = time.monotonic() + need / 50 + 30
            while time.monotonic() < t_end and laptop[-1][1] - laptop[0][1] < need:
                if relay.poll() is not None:
                    dropped = True
                    break
                time.sleep(5)
                done = len(trials) + max(0, laptop[-1][1] - laptop[0][1] - WARMUP) // FRAMES
                print("segment %d: %d frames at the laptop, ~%d/%d trials" % (seg, len(laptop), min(done, args.trials), args.trials), flush=True)
        finally:
            stop_relay(args)
        local = DATA / ("bbb_seq_%s_%d.txt" % (args.links, seg))
        DATA.mkdir(parents=True, exist_ok=True)
        subprocess.run(["scp", "-q", args.bbb + ":" + BBB_SEQ_LOG, str(local)], check=True)
        bbb = [(float(t), int(x)) for t, x in (l.split() for l in local.read_text().split("\n") if len(l.split()) == 2)]
        new = analyse_telemetry(bbb, laptop, args.trials - len(trials), dropped) if bbb else []
        for t in new:
            t["trial"] = len(trials) + 1
            t["segment"] = seg
            trials.append(t)
        if dropped:
            drops += 1
            print("link dropped in segment %d (%d trials so far); restarting the relay" % (seg, len(trials)), flush=True)
    save("telemetry", args, {"trials": trials, "link_drops": drops})


def analyse_telemetry(bbb, laptop, n_trials, dropped=False):
    """Trials of FRAMES consecutive counters after a WARMUP. If the segment ended in a link drop, the trial it
    interrupted is included (marked) and its missing frames count as lost."""
    s0 = bbb[0][1] + WARMUP
    lap = {}
    for t, s in laptop:
        lap.setdefault(s, t)
    trials = []
    for k in range(n_trials):
        lo, hi = s0 + k * FRAMES, s0 + (k + 1) * FRAMES
        got = [(t, s) for t, s in bbb if lo <= s < hi]
        interrupted = bool(got) and max(s for _, s in got) < hi - 50  # stream ended inside this trial
        if not got or (interrupted and not dropped):
            break
        uniq = {s for _, s in got}
        ooo, top = 0, -1
        for _, s in got:
            ooo += s < top
            top = max(top, s)
        at_laptop = uniq & set(lap)
        trials.append({
            "trial": k + 1,
            "bbb_received": len(uniq), "bbb_loss_pct": round(100 * (1 - len(uniq) / FRAMES), 3),
            "bbb_duplicates": len(got) - len(uniq), "bbb_out_of_order": ooo,
            "rate_hz": round((len(got) - 1) / max(got[-1][0] - got[0][0], 1e-3), 2),
            "laptop_received": len(at_laptop), "laptop_loss_pct": round(100 * (1 - len(at_laptop) / len(uniq)), 3),
            "laptop_extra": len({s for s in lap if lo <= s < hi} - uniq),
            "interrupted": interrupted,
        })
        if interrupted:
            break
    return trials


def command(args):
    rlt.on_telemetry = lambda raw: None
    rlt.start_peripheral(args.adapter, "command")
    link = {}

    def connect():
        link["relay"], link["sent"] = start_relay(args, "--stdin-commands")
        send(STOP_FRAME); time.sleep(0.5)
        send(Command(Mode.NEUTRAL, 0, args.low).encode())
        rlt.wait_until(lambda: abs(angle() - args.low) < 1.5, 15)

    def send(frame):
        try:
            link["relay"].stdin.write("CMD %s\n" % frame.hex()); link["relay"].stdin.flush()
        except (BrokenPipeError, OSError):
            pass  # relay gone; the trial fails and the loop reconnects
    angle = lambda: rlt.latest.get("teensy")  # noqa: E731
    trials, drops = [], 0
    try:
        if not rlt.wait_until(lambda: angle() is not None, 5):
            sys.exit("no Teensy USB serial (JOINT lines)")
        connect()
        for n in range(1, args.trials + 1):
            if link["relay"].poll() is not None:
                drops += 1
                if drops > args.max_drops:
                    print("too many link drops, stopping", flush=True)
                    break
                print("link dropped (%d so far); restarting the relay" % drops, flush=True)
                stop_relay(args)
                connect()
            relay, sent = link["relay"], link["sent"]
            send(STOP_FRAME)
            time.sleep(1)
            target = args.angle if n % 2 else args.low
            a0, sign = angle(), (1 if target > angle() else -1)
            n_sent, t0 = len(sent), time.monotonic()
            send(Command(Mode.NEUTRAL, 0, target).encode())
            t_rx = rlt.wait_until(lambda: rlt.latest.get("rx_t", 0) > t0, 5)
            t_mv = rlt.wait_until(lambda: (angle() - a0) * sign >= 0.3, 5)
            row = {"trial": n, "target": target, "relay_sent": len(sent) > n_sent,
                   "teensy_received": t_rx is not None, "moved": t_mv is not None,
                   "rx_ms": None if t_rx is None else round((t_rx - t0) * 1e3, 1),
                   "move_ms": None if t_mv is None else round((t_mv - t0) * 1e3, 1)}
            row["pass"] = row["teensy_received"] and row["moved"]
            row["link_dropped"] = not row["pass"] and relay.poll() is not None
            trials.append(row)
            print(row, flush=True)
            rlt.wait_until(lambda: abs(angle() - target) < 1.5, 15)
        send(STOP_FRAME); time.sleep(0.5)
    finally:
        stop_relay(args)
    save("command", args, {"trials": trials, "faults": rlt.latest.get("faults", 0), "link_drops": drops})


def save(kind, args, result):
    DATA.mkdir(parents=True, exist_ok=True)
    result.update({"links": args.links, "date": datetime.date.today().isoformat(), "planned_trials": args.trials})
    path = DATA / ("%s_%s.json" % (kind, args.links))
    path.write_text(json.dumps(result, indent=1))
    print("saved", path)
    report()


def load(kind):
    out = {}
    for links in LINKS:
        p = DATA / ("%s_%s.json" % (kind, links))
        if p.exists():
            out[links] = json.loads(p.read_text())
    return out


def pct(v):
    return "%.2f %%" % v


def telemetry_md(title, hop, key, extra_cols, intro):
    runs = load("telemetry")
    lines = ["# %s" % title, "", intro, "",
             "**Pass criterion:** every trial loses less than %d %% of its frames." % LOSS_LIMIT, ""]
    if not runs:
        return "\n".join(lines + ["_Not run yet._", ""])
    lines += ["| Link setting | Trials | Frames expected | Frames lost | Overall loss | Worst trial | Trials ≥ %d %% | %s | Result |" % (
        LOSS_LIMIT, " | ".join(c for c, _ in extra_cols)), "|---" * (8 + len(extra_cols)) + "|"]
    for links, r in runs.items():
        tr = r["trials"]
        expected = sum(FRAMES if key == "bbb_loss_pct" else t["bbb_received"] for t in tr)
        got = sum(t["bbb_received"] if key == "bbb_loss_pct" else t["laptop_received"] for t in tr)
        worst = max((t[key] for t in tr), default=0)
        bad = sum(t[key] >= LOSS_LIMIT for t in tr)
        ok = len(tr) == r["planned_trials"] and bad == 0
        lines.append("| %s | %d / %d | %d | %d | %s | %s | %d | %s | **%s** |" % (
            LINK_TEXT[links], len(tr), r["planned_trials"], expected, expected - got,
            pct(100 * (1 - got / expected)) if expected else "-", pct(worst), bad,
            " | ".join(f(tr) for _, f in extra_cols), "PASS" if ok else "FAIL"))
    lines += ["", "Link drops during the run (each one restarts the relay; the trial it interrupted counts its missing "
              "frames as lost and is marked ✱ below): %s." % ", ".join(
                  "%s %d" % (LINK_TEXT[k], r.get("link_drops", 0)) for k, r in runs.items()),
              "", "Run date: %s." % ", ".join("%s %s" % (k, r["date"]) for k, r in runs.items()), "",
              "## Per-trial loss (%s)" % hop, "", "| Trial | " + " | ".join(LINK_TEXT[k] for k in runs) + " |",
              "|---" * (1 + len(runs)) + "|"]
    for i in range(max(len(r["trials"]) for r in runs.values())):
        cells = [(pct(r["trials"][i][key]) + (" ✱" if r["trials"][i].get("interrupted") else ""))
                 if i < len(r["trials"]) else "-" for r in runs.values()]
        lines.append("| %d | %s |" % (i + 1, " | ".join(cells)))
    return "\n".join(lines + [""])


def report():
    TESTS.mkdir(parents=True, exist_ok=True)
    common = ("Method: the Nano runs the sequence-test firmware (`TELEMETRY_SEQ_TEST`), sending telemetry frames at "
              "50 Hz that carry a 32-bit counter. A trial is 1,500 consecutive counters (30 s at 50 Hz), after a 5 s warm-up. "
              "Both BLE links (laptop ↔ BBB, BBB ↔ Nano) are up during the test, as in normal use. Script: "
              "`python3 ble_comm_test.py telemetry --links default|fast` (tests 1 and 3 run together on the same frames).")
    mean_rate = lambda tr: "%.2f Hz" % statistics.mean(t["rate_hz"] for t in tr) if tr else "-"  # noqa: E731
    (TESTS / "01_nano_to_bbb_telemetry.md").write_text(telemetry_md(
        "Test 1: Nano → BeagleBone telemetry at 50 Hz", "Nano → BBB", "bbb_loss_pct",
        [("Mean rate", mean_rate), ("Duplicates", lambda tr: str(sum(t["bbb_duplicates"] for t in tr))),
         ("Out of order", lambda tr: str(sum(t["bbb_out_of_order"] for t in tr)))],
        "Checks that the Arduino Nano can stream 50 Hz telemetry to the BeagleBone over BLE for extended trials. "
        "Loss = counters the Nano produced in the trial that never reached the BBB relay (this includes frames "
        "the Nano could not queue for sending).\n\n" + common))
    (TESTS / "03_bbb_to_laptop_telemetry.md").write_text(telemetry_md(
        "Test 3: BeagleBone → laptop telemetry at 50 Hz", "BBB → laptop", "laptop_loss_pct",
        [("Unexpected frames", lambda tr: str(sum(t["laptop_extra"] for t in tr)))],
        "Checks that the BeagleBone relay can forward 50 Hz telemetry to the laptop over BLE for extended trials. "
        "Loss = frames the BBB received from the Nano that never reached the laptop, so Nano → BBB losses (test 1) "
        "are not counted again. The relay drops a frame rather than block when the laptop link's send buffer is full; "
        "such drops count as loss.\n\n" + common))
    runs = load("command")
    lines = ["# Test 2: BeagleBone → Nano start command", "",
             "Checks that a single command packet sent from the BeagleBone starts a trial every time. Each trial the BBB "
             "relay sends one Neutral (Slow) start command to the Nano over BLE (taken from the relay's stdin, so it "
             "originates on the BBB). The Nano forwards it over I2C, and the trial passes if the Teensy logs "
             "\"Command received\" and its encoder moves 0.3° toward the target. Targets alternate 15° and 5°, with a Stop "
             "and 1 s pause before each command. Normal Nano firmware (I2C build + `nano_head_i2c_latency.patch`). "
             "Script: `python3 ble_comm_test.py command --links default|fast`.", "",
             "**Pass criterion:** every start command delivered and the arm moves (no lost commands).", ""]
    if runs:
        lines += ["| Link setting | Trials | Teensy received | Arm moved | Passed | Median receive time* | Safety stops | Result |",
                  "|---|---|---|---|---|---|---|---|"]
        for links, r in runs.items():
            tr = r["trials"]
            rx = [t["rx_ms"] for t in tr if t["rx_ms"] is not None]
            passed = sum(t["pass"] for t in tr)
            lines.append("| %s | %d / %d | %d | %d | %d | %s | %d | **%s** |" % (
                LINK_TEXT[links], len(tr), r["planned_trials"], sum(t["teensy_received"] for t in tr),
                sum(t["moved"] for t in tr), passed, "%.0f ms" % statistics.median(rx) if rx else "-", r["faults"],
                "PASS" if passed == r["planned_trials"] else "FAIL"))
        lines += ["", "Link drops during the run (the relay was restarted and the remaining trials continued): %s." % ", ".join(
            "%s %d" % (LINK_TEXT[k], r.get("link_drops", 0)) for k, r in runs.items())]
        lines += ["", "\\* From the laptop writing the command to the relay's stdin (over ssh) to the Teensy's log line, "
                  "so it includes the ssh hop; not a latency measurement.", "",
                  "Run date: %s." % ", ".join("%s %s" % (k, r["date"]) for k, r in runs.items())]
        failed = [(k, t) for k, r in runs.items() for t in r["trials"] if not t["pass"]]
        if failed:
            lines += ["", "Failed trials:", ""] + ["- %s, trial %d (target %d°): relay sent=%s, Teensy received=%s, moved=%s%s" % (
                LINK_TEXT[k], t["trial"], t["target"], t["relay_sent"], t["teensy_received"], t["moved"],
                ", link dropped" if t.get("link_dropped") else "") for k, t in failed]
    else:
        lines.append("_Not run yet._")
    notes = TESTS / "notes_command.md"  # hand-written analysis of failures, kept across report rewrites
    if notes.exists():
        lines += ["", notes.read_text().rstrip()]
    (TESTS / "02_bbb_to_nano_commands.md").write_text("\n".join(lines + [""]))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("test", choices=("telemetry", "command", "report"))
    p.add_argument("--links", choices=tuple(LINKS), default="default")
    p.add_argument("--trials", type=int, help="default: 50 telemetry trials, 100 command trials")
    p.add_argument("--adapter", default="CC:BA:BD:CA:FC:B0")
    p.add_argument("--nano-mac", default="28:24:95:56:16:F3")
    p.add_argument("--bbb", default="debian@192.168.7.2")
    p.add_argument("--bbb-password", default="temppwd")
    p.add_argument("--low", type=int, default=5)
    p.add_argument("--angle", type=int, default=15)
    p.add_argument("--serial-log", help="timestamped Nano/Teensy serial log")
    p.add_argument("--max-drops", type=int, default=5, help="give up after this many link drops (each restarts the relay)")
    args = p.parse_args()
    args.trials = args.trials or (100 if args.test == "command" else 50)
    if args.test == "report":
        report()
        sys.exit(0)
    if args.serial_log:
        rlt.log_file = open(args.serial_log, "w")
        threading.Thread(target=rlt.serial_log, args=("NANO", "/dev/serial/by-id/usb-Arduino_Nano_33_BLE_37872824955616F3-if00"), daemon=True).start()
    threading.Thread(target=rlt.serial_log, args=("TEENSY", "/dev/serial/by-id/usb-Teensyduino_Teensy_MIDI_16884530-if00"), daemon=True).start()
    {"telemetry": telemetry, "command": command}[args.test](args)
