#!/usr/bin/env python3
"""
Smart Equipment Safety Interlock - equipment controller
CS244P Fall 2026, Group 13

Run this on every machine the interlock protects, such as a laptop or another
computer. Each one stands in for a piece of equipment's own computer. The
Raspberry Pi 5 is only the server (the broker and pi/hub.py); it doesn't run this.

  * It checks in with its ESP32(s) once a second (ctrl/<name>/heartbeat), so
    each ESP32 knows which machines depend on it.
  * It runs the equipment's job: a stand-in that counts steps and saves
    checkpoints. Replace EquipmentJob._work_step() with real work.
  * SHUTDOWN: when an ESP32 senses a hazard and trips, this script stops the
    job, saves its data, tells the ESP32 it has shut down, and exits with code
    3. It does not power anything off: ending this script is the shutdown.
    Start it again after the operator has fixed the problem and pressed ACK.
  * PAUSE: when it can't hear an ESP32 for 3 s, or the ESP32 rebooted and is
    waiting for ACK, the job pauses and later resumes by itself. Wi-Fi drops
    and broker restarts need nobody; a real hazard always needs a person.
  * If it starts while an ESP32 is already tripped, it waits, paused, for the
    ACK instead of exiting.

Setup, once per machine:
  1. On the Pi:   pi/add_controller.sh <name> <esp32-id>[,<esp32-id>...]
     That makes a folder controller-<name>/ holding controller.env (settings,
     including this machine's MQTT password) and ca.crt.
  2. Copy that folder to the machine and put this script in it.
  3. On the machine:
        pip install paho-mqtt        (Raspberry Pi OS: sudo apt install python3-paho-mqtt)
        python3 safety_controller.py
     It reads controller.env from its own folder, or the file given with --config.

Exit codes: 0 stopped with Ctrl-C, 1 setup problem, 3 safety shutdown.
Log: printed, and kept in safety_data/controller.log next to controller.env.
"""
from __future__ import annotations

import argparse
import json
import logging
import logging.handlers
import os
import re
import signal
import ssl
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

try:
    import paho.mqtt.client as mqtt
except ImportError:
    sys.exit("paho-mqtt is missing: pip install paho-mqtt   (Raspberry Pi OS: sudo apt install python3-paho-mqtt)")

log = logging.getLogger("controller")
HERE = Path(__file__).resolve().parent

HEARTBEAT_TIMEOUT_S = 3.0     # pause after 3 s without an ESP32 heartbeat
RESUME_STABLE_S = 2.0         # an ESP32 must look healthy this long before the job resumes
SUPERVISE_PERIOD_S = 0.1
CHECKIN_PERIOD_S = 1.0
SUMMARY_PERIOD_S = 60.0
EXIT_SAFETY_SHUTDOWN = 3

RUN_STATES = {"NORMAL", "WARNING"}
NAME_RE = re.compile(r"^[A-Za-z0-9_-]+$")   # no '/', '+' or '#': names go into MQTT topics


# --------------------------------------------------------------------------- settings
@dataclass
class Settings:
    """Everything read from controller.env (see load_settings)."""
    host: str
    port: int
    tls_name: str       # name the broker's certificate must carry; empty = the same as host
    name: str           # this machine's controller name; also its MQTT username
    password: str
    ca_file: Path
    devices: list[str]  # the ESP32s this equipment depends on
    data_dir: Path


def read_env_file(path: Path) -> dict:
    """KEY=VALUE lines; blank lines and # comments are ignored."""
    values = {}
    for n, line in enumerate(path.read_text().splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        key, sep, value = line.partition("=")
        if not sep:
            raise ValueError(f"{path}:{n}: expected KEY=VALUE")
        values[key.strip()] = value.strip().strip("'\"")
    return values


def load_settings(config: Path | None, devices_arg: str | None) -> Settings:
    """controller.env first, then environment variables, then --devices."""
    base = config.parent if config else HERE
    values = read_env_file(config) if config else {}
    for key in ("MQTT_HOST", "MQTT_PORT", "MQTT_TLS_NAME", "MQTT_USER", "MQTT_PASSWORD", "MQTT_CA_FILE",
                "PROTECTED_DEVICES", "DATA_DIR"):
        if key in os.environ:
            values[key] = os.environ[key]
    if devices_arg:
        values["PROTECTED_DEVICES"] = devices_arg

    def path(value: str) -> Path:
        p = Path(value).expanduser()
        return p if p.is_absolute() else base / p

    ca_default = base / "ca.crt" if (base / "ca.crt").is_file() else Path("/etc/mosquitto/certs/ca.crt")
    return Settings(
        host=values.get("MQTT_HOST", "localhost"),
        port=int(values.get("MQTT_PORT", "8883")),
        tls_name=values.get("MQTT_TLS_NAME", ""),
        name=values.get("MQTT_USER", ""),
        password=values.get("MQTT_PASSWORD", ""),
        ca_file=path(values["MQTT_CA_FILE"]) if values.get("MQTT_CA_FILE") else ca_default,
        devices=[d.strip() for d in values.get("PROTECTED_DEVICES", "").split(",") if d.strip()],
        data_dir=path(values.get("DATA_DIR", "safety_data")),
    )


def iso(ts: float) -> str:
    """A time.time() value as an ISO-8601 UTC string, for the checkpoint file."""
    return datetime.fromtimestamp(ts, timezone.utc).isoformat(timespec="milliseconds")


def _num(x):
    """A number from JSON, as a float, or None (also for bools)."""
    return float(x) if isinstance(x, (int, float)) and not isinstance(x, bool) else None


# --------------------------------------------------------------------------- the equipment
class EquipmentJob:
    """Stand-in for the equipment's real work, such as a print job or a measurement run.

    Work happens in small steps on its own thread. Between steps it waits on the
    halt flag instead of sleeping, so a stop request interrupts it right away.
    It then saves a checkpoint, and later resumes from that checkpoint (also
    after this script is restarted). Replace _work_step() with the real thing.
    """

    STEP_S = 0.1
    CHECKPOINT_EVERY_S = 10.0

    def __init__(self, checkpoint: Path, on_stopped):
        self.checkpoint = checkpoint
        self.on_stopped = on_stopped          # callback(reaction_s, progress)
        self.progress = self._load()
        self.running = False
        self._halt = threading.Event()
        self._halt.set()                      # start halted: fail safe
        self._go = threading.Event()
        self._shutdown = threading.Event()
        self._halt_requested = time.monotonic()
        self._thread = threading.Thread(target=self._run, name="job", daemon=True)

    def start(self):
        """Start the job thread. The job stays halted until permit()."""
        self._thread.start()

    def halt(self):
        """Ask the job to stop now. Safe from any thread, and harmless if already halted."""
        if not self._halt.is_set():
            self._halt_requested = time.monotonic()
            self._go.clear()
            self._halt.set()

    def permit(self):
        """Let the job run (or resume)."""
        self._halt.clear()
        self._go.set()

    def wait_stopped(self, timeout: float) -> bool:
        """After halt(): wait until the job has stopped and saved its checkpoint."""
        deadline = time.monotonic() + timeout
        while self.running and time.monotonic() < deadline:
            time.sleep(0.005)
        return not self.running

    def shutdown(self):
        """Stop the job for good and wait for its thread to finish (it saves first)."""
        self.halt()
        self._shutdown.set()
        self._go.set()
        self._thread.join(timeout=5)

    def _load(self) -> int:
        """Progress from the checkpoint file, or 0 if there isn't a valid one."""
        try:
            return int(json.loads(self.checkpoint.read_text())["progress"])
        except (OSError, ValueError, KeyError, TypeError):
            return 0

    def _save(self):
        """Write the checkpoint: to a temporary file first, then rename it over the old one."""
        data = {"progress": self.progress, "saved_at": iso(time.time())}
        tmp = self.checkpoint.with_suffix(".tmp")
        try:
            tmp.write_text(json.dumps(data))
            os.replace(tmp, self.checkpoint)  # atomic: a power cut never leaves half a file
        except OSError as e:
            log.error("Checkpoint save failed: %s", e)

    def _work_step(self):
        self.progress += 1                    # one unit of real work would go here

    def _run(self):
        """Job thread: one step every STEP_S while permitted and a checkpoint every
        CHECKPOINT_EVERY_S. On halt: save, then report through on_stopped."""
        last_checkpoint = time.monotonic()
        while not self._shutdown.is_set():
            if self._halt.is_set():
                if self.running:
                    self._save()              # save first, then report stopped
                    self.running = False
                    self.on_stopped(time.monotonic() - self._halt_requested, self.progress)
                self._go.wait(timeout=0.5)
                continue
            if not self.running:
                self.running = True
                log.info("Job running from step %d", self.progress)
            if self._halt.wait(timeout=self.STEP_S):
                continue                      # interrupted mid-step: stop at the top of the loop
            self._work_step()
            if time.monotonic() - last_checkpoint >= self.CHECKPOINT_EVERY_S:
                self._save()
                last_checkpoint = time.monotonic()
        if self.running:
            self._save()
            self.running = False


# --------------------------------------------------------------------------- ESP32s
class Device:
    """What this controller knows about one ESP32 it depends on."""
    def __init__(self, dev_id: str):
        self.id = dev_id
        self.state = "UNKNOWN"
        self.cause = ""
        self.hb: dict = {}
        self.last_hb: float | None = None     # time.monotonic() of the last heartbeat
        self.online: bool | None = None       # from its retained status topic
        self.link_ok = False
        self.healthy_since: float | None = None
        self.seen_running = False             # saw it NORMAL/WARNING since this script started


def make_mqtt_client(client_id: str) -> mqtt.Client:
    """An MQTT client that works with both paho-mqtt 2.x and 1.x."""
    try:
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)  # paho-mqtt 2.x
    except AttributeError:
        return mqtt.Client(client_id=client_id)                                     # paho-mqtt 1.x


class _FixedNameContext(ssl.SSLContext):
    """A TLS context that checks the broker's certificate against one fixed
    name, whatever address paho connects to. That lets MQTT_HOST be a bare IP
    that changes from network to network (e.g. a phone hotspot) while the
    certificate is still fully verified, like the ESP32 does with
    TLS_SERVER_NAME. paho always passes its connect host as server_hostname,
    so it's replaced here."""
    tls_name = ""   # empty: check the connect host, as usual

    def wrap_socket(self, sock, *args, **kwargs):
        if self.tls_name:
            kwargs["server_hostname"] = self.tls_name
        return super().wrap_socket(sock, *args, **kwargs)


def make_tls_context(ca_file: Path, tls_name: str) -> ssl.SSLContext:
    """Verify the broker with our CA, under tls_name (or the connect host if empty)."""
    ctx = _FixedNameContext(ssl.PROTOCOL_TLS_CLIENT)
    ctx.tls_name = tls_name
    ctx.load_verify_locations(cafile=str(ca_file))   # PROTOCOL_TLS_CLIENT: certificate and name required
    return ctx


def describe_trip(ev: dict) -> str:
    """Trip details for the log, e.g. 'TILT 31.2 (limit 25.0)'."""
    text = str(ev.get("cause", "?"))
    if _num(ev.get("value")) is not None:
        text += f" {ev['value']}"
        if _num(ev.get("limit")) is not None:
            text += f" (limit {ev['limit']})"
    return text


# --------------------------------------------------------------------------- controller
class Controller:
    """Connects to the broker, watches this machine's ESP32s, and runs, pauses or
    shuts down the job."""
    def __init__(self, s: Settings):
        self.s = s
        self.topic_checkin = f"ctrl/{s.name}/heartbeat"
        self.topic_status = f"ctrl/{s.name}/status"
        self.lock = threading.RLock()
        self.devices: dict[str, Device] = {d: Device(d) for d in s.devices}
        self.paused = True                   # start paused: fail safe
        self.pause_reason = f"{s.devices[0]}: no heartbeat yet"
        self.paused_since = time.time()
        self.started = time.monotonic()
        self.trip: tuple[str, dict, float] | None = None   # (device, trip details, when it arrived)
        self.exit_code = 0
        self._stop = threading.Event()
        self._wake = threading.Event()

        self.job = EquipmentJob(s.data_dir / "job_checkpoint.json", self._on_job_stopped)

        self.client = make_mqtt_client(f"ctrl-{s.name}")
        self.client.tls_set_context(make_tls_context(s.ca_file, s.tls_name))   # verifies the broker's certificate and name
        self.client.username_pw_set(s.name, s.password)
        # If this script dies or loses the network, the broker tells the ESP32s.
        self.client.will_set(self.topic_status, self._status("OFFLINE"), qos=1, retain=True)
        self.client.reconnect_delay_set(min_delay=1, max_delay=10)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message

    # ----------------------------------------------------------------- main loop
    def run(self) -> int:
        """Main loop, every 0.1 s (sooner when woken): shut down if a trip arrived;
        otherwise check the ESP32s (_supervise), check in every second, and log a
        summary every minute. Returns the exit code."""
        log.info("Controller '%s' protected by %s; broker %s:%d",
                 self.s.name, ", ".join(self.devices), self.s.host, self.s.port)
        self.job.start()
        self.client.connect_async(self.s.host, self.s.port, keepalive=10)
        self.client.loop_start()
        next_checkin = time.monotonic()
        next_summary = time.monotonic() + SUMMARY_PERIOD_S
        try:
            while not self._stop.is_set():
                if self.trip:
                    self._safety_shutdown()
                    break
                now = time.monotonic()
                self._supervise(now)
                if now >= next_checkin:
                    self._check_in()
                    next_checkin = now + CHECKIN_PERIOD_S
                if now >= next_summary:
                    self._log_summary()
                    next_summary = now + SUMMARY_PERIOD_S
                self._wake.wait(SUPERVISE_PERIOD_S)
                self._wake.clear()
        finally:
            self._close()
        return self.exit_code

    def stop(self, *_):
        """Signal handler for Ctrl-C and SIGTERM."""
        self._stop.set()
        self._wake.set()

    def _close(self):
        """On the way out: stop the job and save. Unless this is a safety shutdown
        (already reported), tell the ESP32s we stopped on purpose, so they forget us."""
        self.job.shutdown()                  # halts and saves, if it hasn't already
        if self.exit_code != EXIT_SAFETY_SHUTDOWN:
            log.info("Stopped by the user: job stopped and data saved")
            self._publish_and_wait(self.topic_status, self._status("STOPPED"), retain=True)
        self.client.disconnect()             # a clean disconnect: the broker won't send our last will
        self.client.loop_stop()

    # ----------------------------------------------------------------- shutdown
    def _request_shutdown(self, dev_id: str, ev: dict):
        """Called from MQTT callbacks. Stops the equipment at once; run() does the rest."""
        self.job.halt()                      # first: stop the equipment
        with self.lock:
            if self.trip is None:
                self.trip = (dev_id, ev, time.monotonic())
        self._wake.set()

    def _safety_shutdown(self):
        """Finish a safety shutdown: wait for the job to save, report SHUTDOWN to the
        ESP32s and the hub, and set exit code 3."""
        dev_id, ev, arrived = self.trip
        saved = self.job.wait_stopped(timeout=5)
        stop_ms = (time.monotonic() - arrived) * 1000
        log.warning("SHUTDOWN: %s tripped: %s", dev_id, describe_trip(ev))
        log.warning("Equipment stopped at step %d (%s) %.0f ms after the trip arrived",
                    self.job.progress, "data saved" if saved else "could NOT confirm the save", stop_ms)
        payload = self._status("SHUTDOWN", dev=dev_id, cause=ev.get("cause"),
                               progress=self.job.progress, stopMs=round(stop_ms))
        if self._publish_and_wait(self.topic_status, payload, retain=True):
            log.warning("Told %s that this machine has shut down", ", ".join(self.devices))
        else:
            log.error("Could not report the shutdown (no broker connection); the ESP32 will show this machine as lost")
        log.warning("Exiting. Fix the problem, press ACK on %s, then start this script again.", dev_id)
        self.exit_code = EXIT_SAFETY_SHUTDOWN

    def _publish_and_wait(self, topic: str, payload: str, retain: bool = False, timeout: float = 3.0) -> bool:
        """Publish with QoS 1 and wait up to `timeout` s for the broker to confirm.
        False if not connected or not confirmed."""
        if not self.client.is_connected():
            return False
        try:
            info = self.client.publish(topic, payload, qos=1, retain=retain)
            info.wait_for_publish(timeout)
            return info.is_published()
        except (RuntimeError, ValueError):
            return False

    # ----------------------------------------------------------------- pause / resume
    def _pause(self, reason: str):
        """Halt the job until every ESP32 is healthy again. While already paused, a
        new reason is just logged and reported."""
        with self.lock:
            was_paused, old_reason = self.paused, self.pause_reason
            self.paused, self.pause_reason = True, reason
            if not was_paused:
                self.paused_since = time.time()
        if was_paused:
            if reason != old_reason:         # still paused, but for a new reason: say so
                log.info("Still paused: %s", reason)
                self._check_in()
            return
        self.job.halt()                      # first: stop the equipment
        log.warning("PAUSED: %s", reason)
        self._check_in()

    def _resume(self):
        """Every ESP32 has looked healthy for RESUME_STABLE_S: let the job run again."""
        with self.lock:
            if not self.paused:
                return
            self.paused = False
            lasted = time.time() - self.paused_since
        self.job.permit()
        log.info("RESUMED: every ESP32 is healthy (paused for %.1f s)", lasted)
        self._check_in()

    def _on_job_stopped(self, reaction_s: float, progress: int):
        """Called by the job thread once the job has stopped and saved."""
        log.info("Job stopped at step %d and data saved, %.0f ms after the stop request",
                 progress, reaction_s * 1000)

    def _supervise(self, now: float):
        """Heartbeat watchdog plus the pause/resume decision, 10 times a second."""
        problems, link_changes = [], []
        with self.lock:
            for d in self.devices.values():
                fresh = d.last_hb is not None and now - d.last_hb <= HEARTBEAT_TIMEOUT_S
                if d.last_hb is not None and fresh != d.link_ok:
                    d.link_ok = fresh
                    link_changes.append((d.id, fresh, now - d.last_hb))
                # (No live numbers in these: a changed reason is logged and sent.)
                if d.last_hb is None:
                    problem = f"{d.id}: no heartbeat yet"
                elif not fresh:
                    problem = f"{d.id}: no heartbeat for over {HEARTBEAT_TIMEOUT_S:.0f} s"
                elif d.online is False:
                    problem = f"{d.id}: offline"
                elif d.state == "TRIPPED":
                    problem = f"{d.id} is TRIPPED ({d.cause or '?'}): waiting for ACK on the device"
                elif d.state not in RUN_STATES:
                    problem = f"{d.id}: {d.state}"
                else:
                    problem = None
                if problem:
                    problems.append(problem)
                    d.healthy_since = None
                elif d.healthy_since is None:
                    d.healthy_since = now
            stable = not problems and all(now - d.healthy_since >= RESUME_STABLE_S for d in self.devices.values())
            paused = self.paused

        for dev_id, fresh, age in link_changes:
            if fresh:
                log.info("%s: heartbeat OK", dev_id)
            else:
                log.warning("%s: no heartbeat for %.1f s", dev_id, age)
        if self.trip:
            return
        if problems:
            self._pause(problems[0])
        elif stable and paused:
            self._resume()

    # ----------------------------------------------------------------- MQTT
    def _status(self, state: str, **extra) -> str:
        """JSON for ctrl/<name>/status. "devices" tells each ESP32 whether we depend on it."""
        return json.dumps({"state": state, "devices": list(self.devices), **extra})

    def _check_in(self):
        """ctrl/<name>/heartbeat: RUN or PAUSED (and why). Sent every second and on every change."""
        with self.lock:
            payload = {
                "state": "PAUSED" if self.paused else "RUN",
                "reason": self.pause_reason if self.paused else "",
                "devices": list(self.devices),
                "progress": self.job.progress,
                "up": round(time.monotonic() - self.started, 1),
            }
        if self.client.is_connected():
            self.client.publish(self.topic_checkin, json.dumps(payload), qos=0)

    def _on_connect(self, client, userdata, flags, rc, properties=None):
        """Connected (also after a reconnect): subscribe to this machine's ESP32s and announce ONLINE."""
        if rc != 0:
            log.error("MQTT connect refused: %s (check MQTT_USER / MQTT_PASSWORD in controller.env)", rc)
            return
        log.info("Connected to the broker %s:%d as '%s'", self.s.host, self.s.port, self.s.name)
        topics = []
        for dev_id in self.devices:
            topics += [(f"iot/{dev_id}/heartbeat", 0), (f"iot/{dev_id}/event", 1), (f"iot/{dev_id}/status", 1)]
        client.subscribe(topics)
        client.publish(self.topic_status, self._status("ONLINE"), qos=1, retain=True)
        self._check_in()

    def _on_disconnect(self, client, userdata, *args):
        """paho reconnects by itself. Without heartbeats, _supervise pauses the job after 3 s."""
        if not self._stop.is_set() and not self.trip:
            log.warning("Lost the MQTT broker; reconnecting (the job pauses after %.0f s)", HEARTBEAT_TIMEOUT_S)

    def _on_message(self, client, userdata, msg):
        # Never let an exception escape: it would stop paho's network thread.
        try:
            parts = msg.topic.split("/")
            if len(parts) != 3 or parts[0] != "iot" or parts[1] not in self.devices:
                return
            d, kind = self.devices[parts[1]], parts[2]
            text = msg.payload.decode("utf-8", errors="replace").strip()
            if kind == "status":
                self._handle_status(d, text)
                return
            data = json.loads(text)
            if not isinstance(data, dict):
                raise ValueError("payload is not a JSON object")
            if kind == "heartbeat":
                self._handle_heartbeat(d, data)
            elif kind == "event":
                self._handle_event(d, data)
        except Exception:
            log.exception("Bad message on %s: %r", msg.topic, msg.payload[:200])

    def _handle_heartbeat(self, d: Device, hb: dict):
        """An ESP32's heartbeat: its state and readings. TRIPPED after we saw it running
        means we missed the TRIP event, so shut down anyway."""
        state, cause = str(hb.get("state", "UNKNOWN")), str(hb.get("cause", ""))
        with self.lock:
            d.last_hb = time.monotonic()
            d.hb = hb
            previous, d.state, d.cause = d.state, state, cause
            if state in RUN_STATES:
                d.seen_running = True
            else:
                d.healthy_since = None
            # A hazard trip we didn't get the TRIP event for (it was lost, or
            # arrived while we were disconnected). If the ESP32 was already
            # tripped when this script started, we wait for ACK instead.
            missed_trip = state == "TRIPPED" and cause != "BOOT" and d.seen_running
        if state != previous:
            log.info("%s: %s -> %s", d.id, previous, state)
        if missed_trip:
            self._request_shutdown(d.id, {"cause": cause})

    def _handle_event(self, d: Device, ev: dict):
        """An ESP32's event. TRIP means shut down now; the others are only logged."""
        name = str(ev.get("event", "?"))
        if name == "TRIP":
            # Every TRIP is a hazard (a reboot is a BOOT event, not a TRIP).
            # Shut down unless it happened before this script started.
            age_s = max(0.0, _num(ev.get("ageMs")) or 0.0) / 1000
            new = age_s <= time.monotonic() - self.started
            with self.lock:
                d.state, d.cause = "TRIPPED", str(ev.get("cause", ""))
                d.healthy_since = None      # don't trust its last NORMAL heartbeat any more
            if new:
                self._request_shutdown(d.id, ev)   # react before logging
            log.warning("%s: TRIP %s%s", d.id, describe_trip(ev), "" if new else " (before this script started)")
        elif name == "ACK":
            log.info("%s: ACK (the operator reset the trip)", d.id)
        elif name == "BOOT":
            log.info("%s: rebooted (%s); it stays tripped until ACK", d.id, ev.get("detail", "?"))
        elif name in ("WARNING", "ACK_REJECTED", "SENSOR_RECOVERED"):
            log.info("%s: %s %s", d.id, name, ev.get("detail", ""))

    def _handle_status(self, d: Device, text: str):
        """An ESP32's ONLINE, or OFFLINE (published by the broker when the ESP32 vanished)."""
        with self.lock:
            previous, d.online = d.online, (text == "ONLINE")
            if not d.online:
                d.healthy_since = None
        if previous != d.online:
            log.info("%s: %s", d.id, text)

    def _log_summary(self):
        """Once a minute: our state, job progress, and each ESP32's state and readings."""
        with self.lock:
            parts = [("PAUSED (" + self.pause_reason + ")" if self.paused else "RUNNING")
                     + f" | job step {self.job.progress}"]
            for d in self.devices.values():
                parts.append(f"{d.id}: {d.state} tilt {d.hb.get('tilt', '-')} vib {d.hb.get('vib', '-')}")
        log.info("[summary] " + " | ".join(parts))


# --------------------------------------------------------------------------- CLI
def main() -> int:
    """Read and check the settings, then run the controller. Returns the exit code."""
    parser = argparse.ArgumentParser(description="Safety interlock equipment controller")
    parser.add_argument("--config", type=Path,
                        help="settings file (default: controller.env next to this script)")
    parser.add_argument("--devices", help="comma-separated ESP32 ids; overrides PROTECTED_DEVICES")
    parser.add_argument("-v", "--verbose", action="store_true")
    args = parser.parse_args()

    config = args.config.expanduser() if args.config else HERE / "controller.env"
    if args.config and not config.is_file():
        print(f"Settings file {config} not found", file=sys.stderr)
        return 1
    try:
        s = load_settings(config if config.is_file() else None, args.devices)
    except (OSError, ValueError) as e:
        print(f"Can't read settings: {e}", file=sys.stderr)
        return 1

    # Log to the console and to a rotating file, for explaining gaps later.
    s.data_dir.mkdir(parents=True, exist_ok=True)
    file_log = logging.handlers.RotatingFileHandler(s.data_dir / "controller.log",
                                                    maxBytes=5_000_000, backupCount=5)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(message)s", datefmt="%Y-%m-%d %H:%M:%S",
                        handlers=[logging.StreamHandler(), file_log])

    problems = []
    if not NAME_RE.match(s.name):
        problems.append("MQTT_USER (this controller's name) is missing or has characters other than A-Z a-z 0-9 - _")
    if not s.devices or not all(NAME_RE.match(d) for d in s.devices):
        problems.append("PROTECTED_DEVICES must list ESP32 ids, e.g. esp32-01 or esp32-01,esp32-02")
    if not s.ca_file.is_file():
        problems.append(f"CA certificate {s.ca_file} not found (it comes with controller.env)")
    if not s.password:
        problems.append("MQTT_PASSWORD is not set")
    if problems:
        for p in problems:
            log.error(p)
        log.error("Make the settings with pi/add_controller.sh on the Pi (see the top of this file)")
        return 1

    controller = Controller(s)
    signal.signal(signal.SIGINT, controller.stop)
    signal.signal(signal.SIGTERM, controller.stop)
    return controller.run()


if __name__ == "__main__":
    sys.exit(main())
