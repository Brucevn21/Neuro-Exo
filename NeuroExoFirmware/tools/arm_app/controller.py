"""Shared trial state, durable CSV recording, and background device runtime."""

import asyncio
from collections import deque
from datetime import datetime, timezone
import csv
import json
from pathlib import Path
import threading
import tempfile
import time
import uuid

from devices import BluetoothDevice, SimulatedDevice
from protocol import CAL_MIN_RANGE, CAL_PATIENT_MAX, MAX_ANGLE, Command, Mode, Status, end_reason

CSV_COLUMNS = ["elapsed_ms", "host_timestamp_utc", "current_position_deg",
               "current_A", "patient_effort_Nm", "status", "requested_mode",
               "requested_setting", "requested_target_deg", "source"]


CALIBRATION_MESSAGES = {
    "calibration_complete": "Calibration complete.",
    "calibration_failed": "Calibration failed: the motion was not steady enough. Sweep at least 50° and run it again.",
    "nano_link_lost": "Calibration failed: the Teensy lost contact with the Nano. Check the wiring and power.",
    "trial_timeout": "Calibration failed: the arm stopped moving or took too long. Check motor power.",
}


class TrialRecorder:
    """Never rotates or deletes data. Flushes every sample, including stop sample."""

    def __init__(self, directory, source, command, started):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        self.path = directory / f"trial_{stamp}_{uuid.uuid4().hex[:8]}.csv"
        self.file = self.path.open("x", newline="", encoding="utf-8")
        self.writer = csv.writer(self.file)
        self.writer.writerow(CSV_COLUMNS)
        self.file.flush()
        self.started = started
        self.source = source
        self.command = command
        self.rows = 0

    def append(self, sample, now):
        command = self.command
        self.writer.writerow([
            round((now - self.started) * 1000, 3),
            datetime.now(timezone.utc).isoformat(), round(sample.angle, 3),
            sample.current_a, sample.effort_nm, int(sample.status),
            command.mode.name.lower() if command else "unknown",
            command.setting if command else "", command.target if command else "", self.source,
        ])
        self.file.flush()
        self.rows += 1

    def finish(self, reason):
        self.file.close()
        summary = {"id": self.path.stem, "file": self.path.name,
                   "source": self.source, "samples": self.rows, "result": reason,
                   "mode": self.command.mode.name.lower() if self.command else "unknown"}
        # A sidecar also distinguishes interrupted trials from successful ones.
        self.path.with_suffix(".json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        return summary


class Controller:
    def __init__(self, log_dir):
        self.log_dir = Path(log_dir)
        self.device = None
        self.connected = False
        self.connecting = False
        self.source = "disconnected"
        self.sample = None
        self.last_sample_at = None
        self.pending = None
        self.pending_at = 0.0
        self.command = None
        self.recorder = None
        self.stop_reason = None
        self.stop_written = False
        self.message = "Connect to the simulator or the Nano 33 BLE."
        self.history = deque(maxlen=1500)
        self.trials = self._load_trials()
        self.stale_handled = False
        self.logging_failed = False
        self.trial_started = None
        self.cal_start = None
        self.cal_peak = 0  # furthest angle seen in the current calibration
        self.cal_range = None  # (lo, hi) of the last calibration this app saw complete
        self.after_home = None  # calibration waiting for its Home move to reach 0 deg

    def _load_trials(self):
        trials = []
        for path in sorted(self.log_dir.glob("trial_*.csv"), reverse=True):
            try:
                summary = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
                if not isinstance(summary, dict) or any(key not in summary for key in ("source", "samples", "result", "mode")):
                    raise ValueError("Invalid summary")
            except (OSError, ValueError):
                try:
                    with path.open(newline="", encoding="utf-8") as handle:
                        reader = csv.DictReader(handle)
                        first = next(reader, {})
                        rows = (1 if first else 0) + sum(1 for _ in reader)
                    summary = {"source": first.get("source", "unknown"),
                               "mode": first.get("requested_mode", "unknown"),
                               "samples": rows, "result": "recovered_unfinished"}
                except (OSError, csv.Error, UnicodeError):
                    continue
            # Use actual on-disk names, never paths supplied by metadata.
            summary.update(id=path.stem, file=path.name)
            trials.append(summary)
        return trials

    async def connect(self, source="simulation", identifier=""):
        if self.connected or self.connecting:
            raise ValueError("Disconnect before selecting another device")
        if source not in ("simulation", "bluetooth"):
            raise ValueError("Unknown device type")
        self.connecting = True
        self.source = source
        self.sample = None
        self.last_sample_at = None
        self.stale_handled = False
        self.message = "Connecting…"
        kind = SimulatedDevice if source == "simulation" else BluetoothDevice
        device = kind(self.on_sample, self.on_disconnect)
        self.device = device
        try:
            await device.connect(identifier)
            self.connected = True
            self.message = "Connected. Ready for a trial." if self.last_sample_at is not None else "Connected; waiting for telemetry."
        except BaseException:
            self.device = None
            self.source = "disconnected"
            raise
        finally:
            self.connecting = False

    async def start(self, mode="assistive", setting=2, target=60, home_first=True):
        command = Command(Mode[mode.upper()], setting, target)
        command.encode()
        now = time.monotonic()
        if (not self.connected or self.last_sample_at is None
                or now - self.last_sample_at > 1.5):
            raise ValueError("Fresh device telemetry is required before starting")
        if self.pending or self.sample.active or self.recorder:
            raise ValueError("End the current trial and wait for stop confirmation")
        if self.sample.status & Status.SAFETY_FAULT:
            raise ValueError("Safety fault latched; send Stop before starting")
        if command.mode in (Mode.ASSISTIVE, Mode.RESISTIVE) and not self.sample.status & Status.CALIBRATED:
            raise ValueError("Calibrate the intended range before an assistive or resistive trial")
        homing = home_first and command.mode == Mode.CALIBRATE and abs(self.sample.angle) > 1
        patient_max = command.mode == Mode.CALIBRATE and command.setting == CAL_PATIENT_MAX
        if (command.mode == Mode.CALIBRATE and not patient_max
                and abs(command.target - (0 if homing else self.sample.angle)) < 10):
            raise ValueError("Calibration needs at least 10 degrees of travel")
        if command.mode in (Mode.ASSISTIVE, Mode.RESISTIVE) and self.cal_range:
            # Firmware allows 2 deg of slack past the swept range; telemetry angles are whole degrees.
            lo, hi = self.cal_range
            if min(self.sample.angle, command.target) < lo - 1.5 or max(self.sample.angle, command.target) > hi + 1.5:
                raise ValueError(f"Calibrated range is {lo:.0f}° to {hi:.0f}°, but this trial goes from "
                                 f"{self.sample.angle:.0f}° to {command.target}°. Home into the range or recalibrate.")
        # Catch basic storage failures before commanding motion.
        self.log_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryFile(dir=self.log_dir) as probe:
            probe.write(b"NeuroExo recording preflight\n")
            probe.flush()
        if homing:
            # Calibrate from 0 deg: home first, then on_sample starts the sweep.
            self.after_home, command = command, Command(Mode.HOME, 0, 0)
        self.command = command
        if command.mode == Mode.CALIBRATE:
            # Firmware sweeps from the 0-90 edge; with the patient's max it returns to 0 deg first.
            self.cal_start = 0 if patient_max else min(max(self.sample.angle, 0), 90)
            self.cal_peak = 0
        self.pending, self.pending_at = "start", now
        self.stop_reason = None
        self.logging_failed = False
        self.message = "Homing before calibration." if homing else "Start sent; waiting for MotionActive confirmation."
        try:
            await self.device.start(command)
        except Exception:
            # A write can fail after delivery: cancel any possible motion.
            await self.stop("start_write_failed")
            raise

    async def stop(self, reason="operator_stop"):
        if not self.connected:
            raise ValueError("No connected device; stop cannot be confirmed")
        self.after_home = None
        # Set intent before awaiting; notifications can arrive during a GATT write.
        self.stop_reason = reason
        self.stop_written = False
        self.pending, self.pending_at = "stop", time.monotonic()
        self.message = "Stop requested; waiting for inactive telemetry."
        await self.device.stop()
        self.stop_written = True

    def on_sample(self, sample):
        now = time.monotonic()
        if self.last_sample_at is None and self.pending is None:
            self.message = "Connected. Ready for a trial."
        self.sample, self.last_sample_at = sample, now
        if not sample.status & Status.CALIBRATED:
            self.cal_range = None
        self.stale_handled = False
        if sample.active:
            if self.pending == "start":
                self.pending = None
            if self.trial_started is None:
                self.history.clear()
                self.trial_started = now
                if not self.logging_failed:
                    try:
                        self.recorder = TrialRecorder(self.log_dir, self.source, self.command, now)
                    except OSError as exc:
                        self._logging_error(exc)
                if not self.logging_failed:
                    self.message = "Trial running."
            self.history.append((round(now - self.trial_started, 3), sample.angle, sample.effort_nm))
            if self.command and self.command.mode == Mode.CALIBRATE:
                self.cal_peak = max(self.cal_peak, sample.angle)
        if self.recorder:
            try:
                self.recorder.append(sample, now)
            except OSError as exc:
                self._logging_error(exc)
        if not sample.active:
            if self.recorder:
                terminal = end_reason(sample)
                calibrating = self.command and self.command.mode == Mode.CALIBRATE
                if calibrating and terminal == "device_stopped":
                    terminal = "calibration_complete" if sample.status & Status.CALIBRATED else "calibration_failed"
                reason = terminal if terminal in ("safety_fault", "patient_resisting", "trial_timeout", "invalid_command", "nano_link_lost") else self.stop_reason or terminal
                patient_max = calibrating and self.command.setting == CAL_PATIENT_MAX
                if reason == "calibration_complete":
                    # Patient max: the sweep top is their furthest flexion, capped like the firmware.
                    top = min(self.cal_peak, MAX_ANGLE) if patient_max else self.command.target
                    self.cal_range = tuple(sorted((self.cal_start, top)))
                self._finish(reason)
                if self.after_home and self.command and self.command.mode == Mode.HOME:
                    queued, self.after_home = self.after_home, None
                    if reason == "target_reached":
                        self.message = "Homed. Starting calibration."
                        asyncio.get_running_loop().create_task(self._calibrate_after_home(queued))
                    else:
                        self.message += " Calibration not started."
                if calibrating and reason in CALIBRATION_MESSAGES and self.message.startswith("Trial saved"):
                    self.message = CALIBRATION_MESSAGES[reason]
                    if reason == "calibration_failed" and patient_max and self.cal_peak < CAL_MIN_RANGE:
                        self.message = (f"Calibration failed: the arm reached only {self.cal_peak:.0f}°. "
                                        f"Move it at least {CAL_MIN_RANGE}° during the 10 s window.")
            self.trial_started = None
            if self.pending == "stop" and self.stop_written:
                self.pending = None
                self.command = None
                self.message = "Stop confirmed." if not self.logging_failed else self.message
            elif self.pending != "start":
                self.command = None
            if sample.status & Status.SAFETY_FAULT:
                self.message = "Safety fault latched. Motion stopped; send Stop to clear."

    async def _calibrate_after_home(self, command):
        try:
            await self.start("calibrate", command.setting, command.target, home_first=False)
        except Exception as exc:
            self.message = f"Homed, but calibration did not start: {exc}"

    def _logging_error(self, exc):
        self.logging_failed = True
        self.message = f"Recording failed: {exc}. Requesting stop."
        if self.recorder:
            try:
                self.recorder.file.close()
            except OSError:
                pass
            self.recorder = None
        asyncio.create_task(self._stop_after_logging_error())

    async def _stop_after_logging_error(self):
        error = self.message
        try:
            await self.stop("recording_error")
        except Exception as exc:
            error += f" Stop failed: {exc}"
        self.message = error

    def _finish(self, reason):
        recorder, self.recorder = self.recorder, None
        if recorder:
            try:
                self.trials.insert(0, recorder.finish(reason))
                self.message = f"Trial saved: {reason.replace('_', ' ')}."
            except OSError as exc:
                self.message = f"CSV kept at {recorder.path}; could not save summary: {exc}"

    def on_disconnect(self):
        self.connected = False
        self.after_home = None
        self.pending = None
        self.command = None
        self.trial_started = None
        self._finish("connection_lost_unconfirmed_stop")
        self.message = "Disconnected. Any stop on the device is unconfirmed."

    async def disconnect(self):
        if self.connecting:
            raise ValueError("Connection is still in progress")
        try:
            if self.connected:
                try:
                    await self.stop("disconnected")
                    await asyncio.sleep(0.1)
                finally:
                    await self.device.disconnect()
        finally:
            self.on_disconnect()
            self.device = None

    async def check_timeouts(self):
        now = time.monotonic()
        if self.connected and self.last_sample_at is not None and now - self.last_sample_at > 1.5 and not self.stale_handled:
            self.stale_handled = True
            await self.stop("telemetry_lost")
            self.message = "Telemetry lost. Stop requested; waiting for confirmation."
        if self.pending and now - self.pending_at > 3:
            if self.pending == "start":
                await self.stop("start_unconfirmed")
                self.message = "Start not confirmed. Stop requested; check calibration range and device."
            else:
                await self.disconnect()
                self.message = "Stop not confirmed. Disconnected; check the device."

    def snapshot(self):
        now = time.monotonic()
        age = None if self.last_sample_at is None else now - self.last_sample_at
        fresh = self.connected and age is not None and age <= 1.5
        active = bool(self.sample and self.sample.active)
        status = int(self.sample.status) if self.sample else 0
        return {"connected": self.connected, "connecting": self.connecting,
                "source": self.source, "fresh": fresh, "age_s": age,
                "active": active, "pending": self.pending, "status": status,
                "angle": self.sample.angle if self.sample else 0,
                "current_a": self.sample.current_a if self.sample else 0,
                "effort_nm": self.sample.effort_nm if self.sample else 0,
                "can_start": bool(fresh and not active and not self.pending and not status & Status.SAFETY_FAULT),
                "calibrated": bool(status & Status.CALIBRATED),
                "message": self.message, "history": list(self.history),
                "trials": list(self.trials),
                "target": self.command.target if self.command and self.command.mode not in (Mode.DEMO, Mode.HOME) else (0 if self.command and self.command.mode == Mode.HOME else None),
                "mode": self.command.mode.name.lower() if self.command else None,
                "elapsed_s": now - self.trial_started if self.trial_started is not None else 0,
                "rows": self.recorder.rows if self.recorder else 0}


class Runtime:
    """The device has one owner even when desktop and mobile are open together."""

    def __init__(self, log_dir):
        self.controller = Controller(log_dir)
        self.loop = asyncio.new_event_loop()
        self.lock = threading.Lock()
        self.cached = self.controller.snapshot()
        self.intent_asked = 0.0  # time.monotonic() of the BeagleBone's last INTENT request
        self.intent = threading.Event()  # "Intent to move" pressed; the EEG app reads (and clears) it via the bridge
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        asyncio.set_event_loop(self.loop)
        self.loop.create_task(self._tick())
        self.loop.run_forever()
        tasks = asyncio.all_tasks(self.loop)
        for task in tasks:
            task.cancel()
        if tasks:
            self.loop.run_until_complete(asyncio.gather(*tasks, return_exceptions=True))
        self.loop.close()

    async def _tick(self):
        while True:
            try:
                await self.controller.check_timeouts()
            except Exception as exc:
                self.controller.message = f"Device error: {exc}"
            with self.lock:
                self.cached = self.controller.snapshot()
            await asyncio.sleep(0.05)

    def snapshot(self):
        with self.lock:
            return self.cached

    def submit(self, action, **kwargs):
        if action not in ("connect", "start", "stop", "disconnect"):
            raise ValueError("Unknown action")

        async def invoke():
            try:
                await getattr(self.controller, action)(**kwargs)
                return {"ok": True}
            except Exception as exc:
                self.controller.message = str(exc) or type(exc).__name__
                return {"ok": False, "error": str(exc) or type(exc).__name__}

        return asyncio.run_coroutine_threadsafe(invoke(), self.loop)

    def close(self):
        try:
            self.submit("disconnect").result(timeout=8)
        finally:
            self.loop.call_soon_threadsafe(self.loop.stop)
            self.thread.join(timeout=2)
