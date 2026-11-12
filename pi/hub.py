#!/usr/bin/env python3
"""
Smart Equipment Safety Interlock - data hub (runs on the Raspberry Pi 5)
CS244P Fall 2026, Group 13

The hub is the system's record keeper. It never runs equipment and never
stops for a trip, so it is still logging while ESP32s trip and controllers
(controller/safety_controller.py, on the protected machines) shut down.

  * Logs every ESP32's heartbeats and events, and every controller's check-ins
    and shutdowns, to safety_data/events.jsonl (always) and to InfluxDB
    (optional, for Grafana).
  * Pushes per-device trip limits from device_limits.json to each ESP32 as a
    retained MQTT message, and again within 2 s whenever the file is saved,
    so a manager can change limits without reflashing firmware.
  * Tracks incident counts and time-to-acknowledge per ESP32, and how long
    each controller took to confirm its shutdown after a trip.

pi/setup.sh installs Mosquitto (TLS only, port 8883, its own private CA, a
password per client, per-topic permissions) and this script as the
safety-hub systemd service, which starts on boot and restarts if it crashes.
Its settings are in /etc/safety-hub.env (outside git).

    journalctl -u safety-hub -f          # watch it
    sudo systemctl restart safety-hub    # after editing the .env file

Running by hand instead (for debugging):

    sudo systemctl stop safety-hub
    export MQTT_PASSWORD=<value from /etc/safety-hub.env>
    python3 hub.py

InfluxDB 2.x is optional. Set INFLUX_URL, INFLUX_ORG, INFLUX_BUCKET and
INFLUX_TOKEN in /etc/safety-hub.env to enable it. What it receives:
    heartbeat   tag device; tilt_deg, vib_g, peak_g, state, state_code (0 normal,
                1 warning, 2 tripped), temp_c, rssi, ctrl_run, ctrl_off, ...
    event       tags device, event, cause; fields value, limit, ack_s, confirm_ms,
                detail, count=1 (sum "count" where event="TRIP" for incident counts)
    controller  tag controller; state, state_code (0 run, 1 paused), progress

Logs that explain gaps, kept across reboots: safety_data/hub.log (rotated)
and safety_data/events.jsonl.
"""
from __future__ import annotations

import argparse
import json
import logging
import logging.handlers
import math
import os
import queue
import signal
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import Counter, deque
from datetime import datetime, timezone
from pathlib import Path

try:
    import paho.mqtt.client as mqtt
except ImportError:
    sys.exit("paho-mqtt is missing: sudo apt install python3-paho-mqtt   (or: pip install paho-mqtt)")

log = logging.getLogger("hub")
HERE = Path(__file__).resolve().parent

# --------------------------------------------------------------------------- settings
MQTT_HOST = os.environ.get("MQTT_HOST", "localhost")
MQTT_PORT = int(os.environ.get("MQTT_PORT", "8883"))          # TLS only
MQTT_CA_FILE = os.environ.get("MQTT_CA_FILE", "/etc/mosquitto/certs/ca.crt")
MQTT_USER = os.environ.get("MQTT_USER", "hub")
MQTT_PASSWORD = os.environ.get("MQTT_PASSWORD", "")
DEVICES = os.environ.get("DEVICES", "")                       # ESP32s to expect (others are logged too)
DATA_DIR = Path(os.environ.get("DATA_DIR", HERE / "safety_data"))
LIMITS_FILE = Path(os.environ.get("LIMITS_FILE", HERE / "device_limits.json"))

HEARTBEAT_TIMEOUT_S = 3.0     # same as the controllers and the ESP32
WATCH_PERIOD_S = 0.5
LIMITS_CHECK_PERIOD_S = 2.0
SUMMARY_PERIOD_S = 60.0
CONFIRM_WINDOW_S = 60.0       # a SHUTDOWN this soon after a TRIP counts as confirming it

INFLUX_URL = os.environ.get("INFLUX_URL", "").rstrip("/")   # InfluxDB 2.x; empty = off
INFLUX_ORG = os.environ.get("INFLUX_ORG", "")
INFLUX_BUCKET = os.environ.get("INFLUX_BUCKET", "safety")
INFLUX_TOKEN = os.environ.get("INFLUX_TOKEN", "")

STATE_CODES = {"NORMAL": 0, "WARNING": 1, "TRIPPED": 2}
CTRL_STATE_CODES = {"RUN": 0, "PAUSED": 1}

# Must match the defaults and LIMIT_FIELDS table in the ESP32's src/settings.h.
DEFAULT_LIMITS = {
    "tiltLimitDeg": 25.0,   # trip when tilt from upright exceeds this...
    "tiltHoldMs": 1000,     # ...continuously for this long
    "vibLimitG": 0.5,       # trip when 1-s vibration RMS exceeds this...
    "vibWindows": 3,        # ...for this many 1-s windows in a row
    "impactLimitG": 2.5,    # trip when acceleration minus gravity exceeds this...
    "impactSamples": 2,     # ...for this many 5-ms samples in a row
    "warnFraction": 0.7,    # early warning above this fraction of any limit
}
LIMIT_RANGES = {            # key: (lowest, highest, whole number?)
    "tiltLimitDeg": (2.0, 90.0, False),
    "tiltHoldMs": (0, 10000, True),
    "vibLimitG": (0.02, 4.0, False),
    "vibWindows": (1, 30, True),
    "impactLimitG": (0.5, 7.5, False),
    "impactSamples": (1, 20, True),
    "warnFraction": (0.3, 0.99, False),
}


def clean_limits(raw: dict) -> tuple[dict, list[str]]:
    """Validate one device's merged limits. Returns (limits, problems)."""
    out, problems = {}, []
    for key, value in raw.items():
        if key not in LIMIT_RANGES:
            problems.append(f"unknown key {key!r}")
            continue
        lo, hi, whole = LIMIT_RANGES[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            problems.append(f"{key} must be a number")
            continue
        value = int(round(value)) if whole else float(value)
        if not lo <= value <= hi:
            problems.append(f"{key}={value} outside {lo}..{hi}")
            continue
        out[key] = value
    return out, problems


def _num(x):
    """A finite number from JSON, as a float, or None (also for bools and NaN)."""
    return float(x) if isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) else None


def _int(x):
    """A finite number from JSON, as an int, or None."""
    return int(x) if isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) else None


def _bool(x):
    """A bool from JSON, or None."""
    return x if isinstance(x, bool) else None


def iso(ts: float) -> str:
    """A time.time() value as an ISO-8601 UTC string, for events.jsonl."""
    return datetime.fromtimestamp(ts, timezone.utc).isoformat(timespec="milliseconds")


# --------------------------------------------------------------------------- InfluxDB
def _esc(s) -> str:
    """Escape a measurement, tag or field name for InfluxDB line protocol."""
    return str(s).replace("\\", "\\\\").replace(",", r"\,").replace("=", r"\=").replace(" ", r"\ ")


def _field(v) -> str:
    """A field value in InfluxDB line protocol (ints get an 'i' suffix, strings are quoted)."""
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, int):
        return f"{v}i"
    if isinstance(v, float):
        return repr(v)
    return '"' + str(v).replace("\\", "\\\\").replace('"', '\\"') + '"'


def line_protocol(measurement: str, tags: dict, fields: dict, ts: float) -> str | None:
    """One InfluxDB point: 'measurement,tag=v field=v timestamp_ms'. None if no field has a value."""
    fields = {k: v for k, v in fields.items()
              if v is not None and not (isinstance(v, float) and not math.isfinite(v))}
    if not fields:
        return None
    tag_str = "".join(f",{_esc(k)}={_esc(v)}" for k, v in sorted(tags.items()) if v not in (None, ""))
    field_str = ",".join(f"{_esc(k)}={_field(v)}" for k, v in fields.items())
    return f"{_esc(measurement)}{tag_str} {field_str} {int(ts * 1000)}"


class InfluxWriter:
    """Writes points to InfluxDB from a background thread, so a slow or dead
    database never delays the hub. Points are kept (up to a limit) while
    InfluxDB is unreachable and sent once it is back."""

    def __init__(self):
        self.enabled = bool(INFLUX_URL)
        self._q: queue.Queue[str] = queue.Queue(maxsize=100_000)
        self._backlog: deque[str] = deque(maxlen=200_000)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="influx", daemon=True)
        self._last_error_log = 0.0
        params = {"org": INFLUX_ORG, "bucket": INFLUX_BUCKET, "precision": "ms"}
        self.endpoint = f"{INFLUX_URL}/api/v2/write?{urllib.parse.urlencode(params)}"
        self.headers = {"Content-Type": "text/plain; charset=utf-8", "Authorization": f"Token {INFLUX_TOKEN}"}

    def start(self):
        """Start the sender thread (only if INFLUX_URL is set)."""
        if self.enabled:
            log.info("InfluxDB logging to %s", INFLUX_URL)
            self._thread.start()
        else:
            log.info("InfluxDB disabled (set INFLUX_URL to enable)")

    def write(self, measurement: str, tags: dict, fields: dict, ts: float | None = None):
        """Queue one point. Never blocks: if the queue is full, the point is dropped."""
        if not self.enabled:
            return
        line = line_protocol(measurement, tags, fields, ts if ts is not None else time.time())
        if line:
            try:
                self._q.put_nowait(line)
            except queue.Full:
                pass

    def stop(self):
        """Stop the sender thread, giving it up to 5 s to send what's queued."""
        if self.enabled:
            self._stop.set()
            self._thread.join(timeout=5)

    def _run(self):
        """Sender thread: collect queued points and send up to 5000 per request. On a
        failure, keep them and retry, waiting 1 s, 2 s, 4 s ... up to 30 s."""
        backoff = 1.0
        while True:
            try:
                self._backlog.append(self._q.get(timeout=1.0))
            except queue.Empty:
                pass
            while True:
                try:
                    self._backlog.append(self._q.get_nowait())
                except queue.Empty:
                    break
            if not self._backlog:
                if self._stop.is_set():
                    return
                continue
            batch = [self._backlog.popleft() for _ in range(min(5000, len(self._backlog)))]
            sent, retry = self._post(batch)
            if sent or not retry:
                backoff = 1.0
                continue
            self._backlog.extendleft(reversed(batch))
            if self._stop.is_set():
                return
            self._stop.wait(backoff)
            backoff = min(backoff * 2, 30.0)

    def _post(self, lines: list[str]) -> tuple[bool, bool]:
        """Returns (sent, worth_retrying)."""
        req = urllib.request.Request(self.endpoint, data="\n".join(lines).encode(),
                                     headers=self.headers, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=5):
                return True, False
        except urllib.error.HTTPError as e:
            retry = e.code == 429 or e.code >= 500
            self._log_error(f"InfluxDB HTTP {e.code}: {e.read()[:200]!r}"
                            + ("" if retry else " (batch dropped)"))
            return False, retry
        except (urllib.error.URLError, OSError) as e:
            self._log_error(f"InfluxDB unreachable ({e}); {len(self._backlog) + len(lines)} points waiting")
            return False, True

    def _log_error(self, msg: str):
        """Log at most one warning every 30 s, so a dead database doesn't flood the log."""
        now = time.monotonic()
        if now - self._last_error_log > 30:
            self._last_error_log = now
            log.warning(msg)


class EventLog:
    """Append-only JSON-lines file of every event: works without InfluxDB."""

    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._lock = threading.Lock()

    def write(self, record: dict):
        """Append one record as a line of JSON."""
        line = json.dumps(record, separators=(",", ":"))
        with self._lock:
            try:
                with self.path.open("a") as f:
                    f.write(line + "\n")
            except OSError as e:
                log.error("Can't write %s: %s", self.path, e)


# --------------------------------------------------------------------------- what the hub tracks
class Device:
    """One ESP32."""

    def __init__(self, dev_id: str):
        self.id = dev_id
        self.state = "UNKNOWN"
        self.hb: dict = {}
        self.last_hb: float | None = None     # time.monotonic() of the last heartbeat
        self.last_seq: int | None = None
        self.missed_hb = 0
        self.online: bool | None = None       # from the retained status topic
        self.link_ok = False
        self.trips: Counter = Counter()
        self.ack_times_s: list[float] = []
        self.boots = 0
        self.last_trip_at: float | None = None   # time.time() of the last TRIP


class Ctrl:
    """One controller (a machine running controller/safety_controller.py)."""

    def __init__(self, name: str):
        self.name = name
        self.state = "UNKNOWN"                # RUN / PAUSED from check-ins; ONLINE / SHUTDOWN / ... from status
        self.devices: list[str] = []
        self.last_hb: float | None = None
        self.link_ok = False
        self.shutdowns = 0
        self.confirm_ms: list[float] = []     # trip -> SHUTDOWN confirmed


def make_mqtt_client(client_id: str) -> mqtt.Client:
    """An MQTT client that works with both paho-mqtt 2.x and 1.x."""
    try:
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)  # paho-mqtt 2.x
    except AttributeError:
        return mqtt.Client(client_id=client_id)                                     # paho-mqtt 1.x


# --------------------------------------------------------------------------- hub
class Hub:
    """Listens to every ESP32 and controller through the broker, logs what they
    do, and sends each ESP32 its trip limits."""
    def __init__(self, host: str, port: int, devices: list[str], data_dir: Path, limits_file: Path):
        self.host, self.port = host, port
        self.limits_file = limits_file
        self.lock = threading.RLock()
        self.devices: dict[str, Device] = {d: Device(d) for d in devices}
        self.ctrls: dict[str, Ctrl] = {}
        self._stop = threading.Event()
        self._limits_mtime: float | None = None
        self._file_limits: dict = {}

        self.influx = InfluxWriter()
        self.events = EventLog(data_dir / "events.jsonl")

        self.client = make_mqtt_client("safety-hub")
        self.client.tls_set(ca_certs=str(MQTT_CA_FILE))   # verifies the broker's certificate and name
        self.client.username_pw_set(MQTT_USER, MQTT_PASSWORD)
        self.client.reconnect_delay_set(min_delay=1, max_delay=10)
        self.client.on_connect = self._on_connect
        self.client.on_disconnect = self._on_disconnect
        self.client.on_message = self._on_message

    # ----------------------------------------------------------------- main loop
    def run(self):
        """Main loop until stop(): every 0.5 s check for missing heartbeats, every 2 s
        reload device_limits.json if it changed, and log a summary every minute.
        MQTT messages are handled on paho's own thread (loop_start)."""
        log.info("Hub starting; broker %s:%d; expecting %s", self.host, self.port,
                 ", ".join(self.devices) or "any ESP32")
        self._check_limits_file()
        self.influx.start()
        self.client.connect_async(self.host, self.port, keepalive=10)
        self.client.loop_start()
        next_limits = time.monotonic()
        next_summary = time.monotonic() + SUMMARY_PERIOD_S
        try:
            while not self._stop.is_set():
                now = time.monotonic()
                self._watch(now)
                if now >= next_limits:
                    self._check_limits_file()
                    next_limits = now + LIMITS_CHECK_PERIOD_S
                if now >= next_summary:
                    self._log_summary()
                    next_summary = now + SUMMARY_PERIOD_S
                self._stop.wait(WATCH_PERIOD_S)
        finally:
            log.info("Hub stopping")
            self.client.disconnect()
            self.client.loop_stop()
            self.influx.stop()

    def stop(self, *_):
        """Signal handler for Ctrl-C and systemctl stop."""
        self._stop.set()

    def _watch(self, now: float):
        """Log every heartbeat that goes missing or comes back, for ESP32s and controllers."""
        changes = []
        with self.lock:
            for item, kind in [(d, "device") for d in self.devices.values()] + \
                              [(c, "controller") for c in self.ctrls.values()]:
                if item.last_hb is None:
                    continue
                if kind == "controller" and item.state not in CTRL_STATE_CODES:
                    continue                  # shut down / stopped: silence is expected
                fresh = now - item.last_hb <= HEARTBEAT_TIMEOUT_S
                if fresh != item.link_ok:
                    item.link_ok = fresh
                    changes.append((kind, item.id if kind == "device" else item.name, fresh, now - item.last_hb))
        for kind, name, fresh, age in changes:
            if fresh:
                log.info("%s: heartbeat OK", name)
                self._record(name, "LINK_UP" if kind == "device" else "CTRL_LINK_UP")
            else:
                log.warning("%s: no heartbeat for %.1f s", name, age)
                self._record(name, "HEARTBEAT_LOST" if kind == "device" else "CTRL_LOST", value=age)

    # ----------------------------------------------------------------- MQTT
    def _on_connect(self, client, userdata, flags, rc, properties=None):
        """Connected (also after every reconnect): subscribe to every ESP32 and
        controller topic, and send each known ESP32 its limits."""
        if rc != 0:
            log.error("MQTT connect refused: %s (check MQTT_PASSWORD in /etc/safety-hub.env)", rc)
            return
        log.info("Connected to MQTT broker %s:%d", self.host, self.port)
        client.subscribe([("iot/+/heartbeat", 0), ("iot/+/event", 1), ("iot/+/status", 1),
                          ("ctrl/+/heartbeat", 0), ("ctrl/+/status", 1)])
        with self.lock:
            ids = list(self.devices)
        for dev_id in ids:
            self._publish_limits(dev_id)

    def _on_disconnect(self, client, userdata, *args):
        """paho reconnects by itself; just log it."""
        if not self._stop.is_set():
            log.warning("Lost the MQTT broker; reconnecting")

    def _on_message(self, client, userdata, msg):
        # Never let an exception escape: it would stop paho's network thread.
        try:
            parts = msg.topic.split("/")
            if len(parts) != 3 or parts[0] not in ("iot", "ctrl"):
                return
            name, kind = parts[1], parts[2]
            text = msg.payload.decode("utf-8", errors="replace").strip()
            if parts[0] == "iot" and kind == "status":
                self._handle_status(name, text, msg.retain)
                return
            data = json.loads(text)
            if not isinstance(data, dict):
                raise ValueError("payload is not a JSON object")
            if parts[0] == "ctrl":
                self._handle_ctrl(name, kind, data, msg.retain)
            elif kind == "heartbeat":
                self._handle_heartbeat(name, data)
            elif kind == "event":
                self._handle_event(name, data)
        except Exception:
            log.exception("Bad message on %s: %r", msg.topic, msg.payload[:200])

    # ----------------------------------------------------------------- ESP32s
    def _device(self, dev_id: str) -> tuple[Device, bool]:
        """Caller holds self.lock. Returns (device, newly_seen)."""
        d = self.devices.get(dev_id)
        if d:
            return d, False
        d = self.devices[dev_id] = Device(dev_id)
        log.info("New ESP32 %s", dev_id)
        return d, True

    def _handle_heartbeat(self, dev_id: str, hb: dict):
        """iot/<id>/heartbeat, every second: count missed heartbeats from the sequence
        numbers, log state changes, and send the readings to InfluxDB."""
        with self.lock:
            d, new = self._device(dev_id)
            seq = _int(hb.get("seq"))
            if seq is not None and d.last_seq is not None and seq > d.last_seq + 1:
                d.missed_hb += seq - d.last_seq - 1
            d.last_seq = seq
            d.last_hb = time.monotonic()
            d.hb = hb
            previous, d.state = d.state, str(hb.get("state", "UNKNOWN"))
        if new:
            self._publish_limits(dev_id)
        if d.state != previous:
            log.info("%s: %s -> %s", dev_id, previous, d.state)

        lim = hb.get("lim") if isinstance(hb.get("lim"), dict) else {}
        up = _num(hb.get("up"))
        self.influx.write("heartbeat", {"device": dev_id}, {
            "state": d.state,
            "state_code": STATE_CODES.get(d.state, -1),
            "cause": str(hb.get("cause", "")),
            "tilt_deg": _num(hb.get("tilt")),
            "vib_g": _num(hb.get("vib")),
            "peak_g": _num(hb.get("peak")),
            "temp_c": _num(hb.get("tempC")),
            "rssi": _int(hb.get("rssi")),
            "ready": _bool(hb.get("ready")),
            "sensor_ok": _bool(hb.get("sensorOk")),
            "ctrl_ok": _bool(hb.get("ctrlOk")),
            "ctrl_run": _int(hb.get("ctrlRun")),
            "ctrl_paused": _int(hb.get("ctrlPaused")),
            "ctrl_off": _int(hb.get("ctrlOff")),
            "ctrl_lost": _int(hb.get("ctrlLost")),
            "trips_since_boot": _int(hb.get("trips")),
            "max_loop_us": _int(hb.get("maxLoopUs")),
            "uptime_s": up / 1000 if up is not None else None,
            "tilt_limit": _num(lim.get("tilt")),
            "vib_limit": _num(lim.get("vib")),
            "impact_limit": _num(lim.get("impact")),
        })

    def _handle_event(self, dev_id: str, ev: dict):
        """iot/<id>/event: count trips by cause, time to ACK and reboots, then log and
        record the event at the time it happened on the ESP32 (ageMs)."""
        name = str(ev.get("event", "?"))
        cause = ev.get("cause")
        age_ms = _num(ev.get("ageMs")) or 0.0
        when = time.time() - max(0.0, age_ms) / 1000    # when it happened, not when it arrived
        ack_s = None
        with self.lock:
            d, new = self._device(dev_id)
            if name == "TRIP":
                d.trips[cause] += 1
                d.last_trip_at = when
            elif name == "ACK":
                d.last_trip_at = None         # a SHUTDOWN after this isn't confirming that trip
                ack_ms = _num(ev.get("ackMs"))
                if ack_ms is not None:
                    ack_s = ack_ms / 1000
                    if cause != "BOOT":
                        d.ack_times_s.append(ack_s)
            elif name == "BOOT":
                d.boots += 1
        if new:
            self._publish_limits(dev_id)

        text = f"{dev_id}: {name}"
        if cause:
            text += f" cause={cause}"
        if _num(ev.get("value")) is not None:
            text += f" value={ev['value']}"
        if _num(ev.get("limit")) is not None:
            text += f" limit={ev['limit']}"
        if ack_s is not None:
            text += f" acknowledged after {ack_s:.1f} s"
        if ev.get("detail"):
            text += f" ({ev['detail']})"
        (log.warning if name in ("TRIP", "ACK_REJECTED", "CONFIG_REJECTED") else log.info)(text)

        self._record(dev_id, name, cause=cause, value=_num(ev.get("value")), limit=_num(ev.get("limit")),
                     ack_s=ack_s, detail=ev.get("detail"), when=when, extra=ev)

    def _handle_status(self, dev_id: str, text: str, retained: bool):
        """iot/<id>/status: ONLINE, or OFFLINE (published by the broker when an ESP32 vanishes)."""
        with self.lock:
            d, new = self._device(dev_id)
            previous, d.online = d.online, (text == "ONLINE")
        if new:
            self._publish_limits(dev_id)
        if previous != d.online:
            log.info("%s: %s%s", dev_id, text, " (retained)" if retained else "")
            if not retained:                  # a retained copy is old news from before this hub started
                self._record(dev_id, text)

    # ----------------------------------------------------------------- controllers
    def _handle_ctrl(self, name: str, kind: str, data: dict, retained: bool):
        """ctrl/<name>/heartbeat and ctrl/<name>/status. A SHUTDOWN within 60 s of a TRIP
        gives how long that controller took to confirm it had shut down."""
        state = str(data.get("state", "?"))
        confirm_ms = None
        with self.lock:
            c = self.ctrls.get(name)
            if c is None:
                c = self.ctrls[name] = Ctrl(name)
            devices = data.get("devices")
            if isinstance(devices, list):
                c.devices = [str(x) for x in devices]
            if kind == "heartbeat":
                c.last_hb = time.monotonic()
            previous = c.state
            if kind == "heartbeat" or state != "ONLINE" or previous not in CTRL_STATE_CODES:
                c.state = state               # a retained ONLINE must not hide RUN / PAUSED
            if state == "SHUTDOWN" and not retained:
                c.shutdowns += 1
                d = self.devices.get(str(data.get("dev")))
                if d and d.last_trip_at and time.time() - d.last_trip_at <= CONFIRM_WINDOW_S:
                    confirm_ms = (time.time() - d.last_trip_at) * 1000
                    c.confirm_ms.append(confirm_ms)

        if kind == "heartbeat":
            self.influx.write("controller", {"controller": name}, {
                "state": state, "state_code": CTRL_STATE_CODES.get(state, -1),
                "progress": _int(data.get("progress")), "reason": str(data.get("reason", "")),
            })
        if c.state == previous:
            return
        if retained:
            log.info("controller %s: %s (retained, from before this hub started)", name, state)
            return
        if state == "SHUTDOWN":
            log.warning("controller %s SHUT DOWN after %s %s%s", name, data.get("dev"), data.get("cause"),
                        f", confirmed {confirm_ms:.0f} ms after the trip" if confirm_ms is not None else "")
            self._record(name, "CTRL_SHUTDOWN", cause=data.get("cause"), confirm_ms=confirm_ms,
                         detail=f"after {data.get('dev')} tripped", extra=data)
        elif state == "PAUSED":
            log.info("controller %s paused: %s", name, data.get("reason", ""))
            self._record(name, "CTRL_PAUSED", detail=data.get("reason"))
        elif state == "RUN":
            log.info("controller %s running (protected by %s)", name, ", ".join(c.devices))
            self._record(name, "CTRL_RUN")
        elif state in ("ONLINE", "STOPPED", "OFFLINE"):
            log.info("controller %s %s", name, {"ONLINE": "connected", "STOPPED": "stopped by its user",
                                                  "OFFLINE": "disconnected unexpectedly"}[state])
            self._record(name, f"CTRL_{state}")

    # ----------------------------------------------------------------- logging
    def _record(self, source: str, event: str, cause=None, value=None, limit=None, ack_s=None,
                confirm_ms=None, detail=None, when: float | None = None, extra: dict | None = None):
        """Write one event to events.jsonl and InfluxDB."""
        when = when if when is not None else time.time()
        record = {"time": iso(when), "device": source, "event": event}
        if extra:
            record.update({k: v for k, v in extra.items() if k not in ("dev", "event", "state")})
        for key, val in (("cause", cause), ("value", value), ("limit", limit), ("ack_s", ack_s),
                         ("confirm_ms", confirm_ms), ("detail", detail)):
            if val is not None:
                record[key] = val
        self.events.write(record)
        self.influx.write("event", {"device": source, "event": event, "cause": cause or "NONE"}, {
            "value": value, "limit": limit, "ack_s": ack_s, "confirm_ms": confirm_ms,
            "detail": str(detail) if detail is not None else None, "count": 1,
        }, ts=when)

    # ----------------------------------------------------------------- limits
    def _write_limits_template(self):
        """First start: create device_limits.json with the defaults and an empty
        entry for each expected ESP32."""
        template = {
            "_help": ("Trip limits pushed to each ESP32. 'default' applies to every device; "
                      "a device entry overrides only the keys it lists. Saved edits are sent "
                      "within 2 seconds. Ranges: " +
                      ", ".join(f"{k} {lo}..{hi}" for k, (lo, hi, _) in LIMIT_RANGES.items())),
            "default": DEFAULT_LIMITS,
            **{dev_id: {} for dev_id in self.devices},
        }
        self.limits_file.parent.mkdir(parents=True, exist_ok=True)
        self.limits_file.write_text(json.dumps(template, indent=2) + "\n")
        log.info("Created %s with default limits", self.limits_file)

    def _check_limits_file(self):
        """Reload device_limits.json if it changed since the last check, and send
        every ESP32 its limits."""
        try:
            if not self.limits_file.exists():
                self._write_limits_template()
            mtime = self.limits_file.stat().st_mtime
            if mtime == self._limits_mtime:
                return
            self._limits_mtime = mtime
            data = json.loads(self.limits_file.read_text())
            if not isinstance(data, dict):
                raise ValueError("top level must be a JSON object")
        except (OSError, ValueError) as e:
            log.error("Can't use %s: %s (keeping previous limits)", self.limits_file, e)
            return
        self._file_limits = {k: v for k, v in data.items() if not k.startswith("_") and isinstance(v, dict)}
        log.info("Limits loaded from %s", self.limits_file)
        with self.lock:
            ids = set(self.devices) | (set(self._file_limits) - {"default"})
        for dev_id in sorted(ids):
            self._publish_limits(dev_id)

    def limits_for(self, dev_id: str) -> dict | None:
        """This ESP32's limits: the defaults, then the file's "default" entry, then its
        own entry. None if any value is invalid (then nothing is sent)."""
        merged = {**DEFAULT_LIMITS, **self._file_limits.get("default", {}), **self._file_limits.get(dev_id, {})}
        limits, problems = clean_limits(merged)
        if problems:
            log.error("Limits for %s not sent: %s", dev_id, "; ".join(problems))
            return None
        return limits

    def _publish_limits(self, dev_id: str):
        """Send one ESP32 its limits on iot/<id>/config."""
        limits = self.limits_for(dev_id)
        if limits is None or not self.client.is_connected():
            return                      # _on_connect publishes everything again
        # Retained, so the ESP32 gets it every time it (re)connects.
        self.client.publish(f"iot/{dev_id}/config", json.dumps(limits), qos=1, retain=True)
        log.info("Limits -> %s: %s", dev_id, limits)

    # ----------------------------------------------------------------- summary
    def _log_summary(self):
        """Once a minute: each ESP32's state, readings, trips and ACK times, and each
        controller's state and shutdowns."""
        with self.lock:
            parts = []
            for d in self.devices.values():
                trips = sum(d.trips.values())
                by_cause = ", ".join(f"{c} {n}" for c, n in d.trips.most_common())
                ack = (f" | avg time to ACK {sum(d.ack_times_s) / len(d.ack_times_s):.1f} s"
                       if d.ack_times_s else "")
                parts.append(f"{d.id}: {d.state} tilt {d.hb.get('tilt', '-')} vib {d.hb.get('vib', '-')}"
                             f" | trips {trips}{f' ({by_cause})' if by_cause else ''}{ack}"
                             f" | missed heartbeats {d.missed_hb} | boots {d.boots}")
            for c in self.ctrls.values():
                confirm = (f" | avg shutdown confirmed {sum(c.confirm_ms) / len(c.confirm_ms):.0f} ms after trip"
                           if c.confirm_ms else "")
                parts.append(f"controller {c.name} ({', '.join(c.devices)}): {c.state}"
                             f" | shutdowns {c.shutdowns}{confirm}")
        log.info("[summary] " + ("\n    ".join(parts) if parts else "nothing heard yet"))


# --------------------------------------------------------------------------- CLI
def main() -> int:
    """Parse the command line, set up logging, and run the hub until it's stopped."""
    parser = argparse.ArgumentParser(description="Safety interlock data hub for the Raspberry Pi")
    parser.add_argument("--broker", default=MQTT_HOST, help="MQTT broker host (default: %(default)s)")
    parser.add_argument("--port", type=int, default=MQTT_PORT)
    parser.add_argument("--devices", default=DEVICES,
                        help="comma-separated ESP32 ids to expect (others are logged too)")
    parser.add_argument("--data-dir", type=Path, default=DATA_DIR)
    parser.add_argument("--limits", type=Path, default=LIMITS_FILE, help="per-device limits JSON file")
    parser.add_argument("-v", "--verbose", action="store_true")
    args = parser.parse_args()

    # Log to the console (journald when run as a service) and to a rotating
    # file that survives reboots, for explaining gaps in the 72-hour run.
    args.data_dir.mkdir(parents=True, exist_ok=True)
    file_log = logging.handlers.RotatingFileHandler(args.data_dir / "hub.log",
                                                    maxBytes=5_000_000, backupCount=5)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(message)s", datefmt="%Y-%m-%d %H:%M:%S",
                        handlers=[logging.StreamHandler(), file_log])
    if not MQTT_PASSWORD:
        log.warning("MQTT_PASSWORD is not set; the broker will refuse the connection")
    if not Path(MQTT_CA_FILE).is_file():
        log.error("CA certificate %s not found (run pi/setup.sh, or set MQTT_CA_FILE)", MQTT_CA_FILE)
        return 1

    devices = [d.strip() for d in args.devices.split(",") if d.strip()]
    hub = Hub(args.broker, args.port, devices, args.data_dir, args.limits)
    signal.signal(signal.SIGINT, hub.stop)
    signal.signal(signal.SIGTERM, hub.stop)
    hub.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
