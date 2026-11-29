#!/usr/bin/env python3
"""Safety interlock data hub: logs every ESP32 and controller message to InfluxDB for Grafana."""
import json
import logging
import os
import queue
import signal
import threading
import time
import urllib.parse
import urllib.request

import paho.mqtt.client as mqtt

log = logging.getLogger("hub")
env = os.environ.get

MQTT_HOST = env("MQTT_HOST", "localhost")
MQTT_PORT = int(env("MQTT_PORT", "8883"))
MQTT_CA_FILE = env("MQTT_CA_FILE", "/etc/mosquitto/certs/ca.crt")
INFLUX_URL = env("INFLUX_URL", "").rstrip("/")

HEARTBEAT_TIMEOUT_S = 3.0
CONFIRM_WINDOW_S = 60.0       # a SHUTDOWN this soon after a TRIP confirms it
STATE_CODES = {"NORMAL": 0, "WARNING": 1, "TRIPPED": 2}
CTRL_STATE_CODES = {"RUN": 0, "PAUSED": 1}


def as_float(value):
    """InfluxDB rejects a field whose type changes, and the ESP32 sends 0.0 as 0."""
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) else None


class Influx:
    """Sends points to InfluxDB from a background thread, so a slow database never delays the hub."""

    def __init__(self):
        self.points = queue.Queue(maxsize=100_000)
        self.url = f"{INFLUX_URL}/api/v2/write?" + urllib.parse.urlencode(
            {"org": env("INFLUX_ORG", ""), "bucket": env("INFLUX_BUCKET", "safety"), "precision": "ms"})
        self.headers = {"Authorization": f"Token {env('INFLUX_TOKEN', '')}"}
        if INFLUX_URL:
            threading.Thread(target=self.send_loop, daemon=True).start()
        else:
            log.warning("INFLUX_URL is not set: nothing will reach Grafana")

    def write(self, measurement, tags, fields):
        fields = {key: value for key, value in fields.items() if value is not None}
        if not INFLUX_URL or not fields:
            return
        def escape(text):
            return str(text).replace(",", r"\,").replace("=", r"\=").replace(" ", r"\ ")
        def field_value(value):
            if isinstance(value, bool):
                return str(value).lower()
            if isinstance(value, int):
                return f"{value}i"
            if isinstance(value, float):
                return repr(value)
            return '"' + str(value).replace("\\", "\\\\").replace('"', '\\"') + '"'
        tag_text = "".join(f",{escape(key)}={escape(value)}" for key, value in sorted(tags.items()) if value)
        field_text = ",".join(f"{escape(key)}={field_value(value)}" for key, value in fields.items())
        try:
            self.points.put_nowait(f"{measurement}{tag_text} {field_text} {int(time.time() * 1000)}")
        except queue.Full:
            pass

    def send_loop(self):
        while True:
            batch = [self.points.get()]
            while len(batch) < 5000 and not self.points.empty():
                batch.append(self.points.get_nowait())
            try:
                request = urllib.request.Request(self.url, "\n".join(batch).encode(), self.headers, method="POST")
                urllib.request.urlopen(request, timeout=5).close()
            except OSError as error:
                log.warning("InfluxDB write failed (%s); %d points dropped", error, len(batch))


class Hub:
    def __init__(self):
        self.lock = threading.Lock()
        self.last_heartbeat_at = {}     # ESP32 id -> time.monotonic() of its last heartbeat
        self.heartbeat_ok = {}          # ESP32 id -> heartbeat currently arriving
        self.last_trip_at = {}          # ESP32 id -> time.time() of its last TRIP, until ACK
        self.ctrl_states = {}           # controller name -> last RUN / PAUSED
        self.stop_event = threading.Event()
        self.influx = Influx()
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="safety-hub")
        self.client.tls_set(ca_certs=MQTT_CA_FILE)
        self.client.username_pw_set(env("MQTT_USER", "hub"), env("MQTT_PASSWORD", ""))
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message

    def run(self):
        self.client.connect_async(MQTT_HOST, MQTT_PORT, keepalive=10)
        self.client.loop_start()
        while not self.stop_event.wait(0.5):
            self.check_heartbeats()
        self.client.disconnect()
        self.client.loop_stop()

    def check_heartbeats(self):
        """Record each ESP32 whose heartbeat stops (HEARTBEAT_LOST) or comes back (LINK_UP)."""
        now = time.monotonic()
        with self.lock:
            changes = []
            for dev_id, last_at in self.last_heartbeat_at.items():
                arriving = now - last_at <= HEARTBEAT_TIMEOUT_S
                if arriving != self.heartbeat_ok.get(dev_id):
                    self.heartbeat_ok[dev_id] = arriving
                    changes.append((dev_id, arriving, now - last_at))
        for dev_id, arriving, age_s in changes:
            self.record(dev_id, "LINK_UP" if arriving else "HEARTBEAT_LOST", value=None if arriving else age_s)

    def on_connect(self, client, userdata, flags, reason_code, properties=None):
        if reason_code != 0:
            log.error("MQTT connect refused: %s (check MQTT_PASSWORD in /etc/safety-hub.env)", reason_code)
            return
        log.info("Connected to the broker")
        client.subscribe([("iot/+/heartbeat", 0), ("iot/+/event", 1), ("iot/+/status", 1),
                          ("ctrl/+/heartbeat", 0), ("ctrl/+/status", 1)])

    def on_message(self, client, userdata, msg):
        try:   # an exception here would stop paho's thread
            kind, name, topic = msg.topic.split("/")
            text = msg.payload.decode(errors="replace")
            if kind == "iot" and topic == "status":
                if not msg.retain:   # a retained copy is old news
                    self.record(name, text)
            elif kind == "iot" and topic == "heartbeat":
                self.handle_heartbeat(name, json.loads(text))
            elif kind == "iot" and topic == "event":
                self.handle_event(name, json.loads(text))
            elif kind == "ctrl" and not msg.retain:
                self.handle_ctrl(name, topic, json.loads(text))
        except Exception:
            log.exception("Bad message on %s: %r", msg.topic, msg.payload[:200])

    def handle_heartbeat(self, dev_id, heartbeat):
        with self.lock:
            self.last_heartbeat_at[dev_id] = time.monotonic()
        state = str(heartbeat.get("state"))
        limits = heartbeat.get("lim") or {}
        self.influx.write("heartbeat", {"device": dev_id}, {
            "state": state, "state_code": STATE_CODES.get(state, -1), "cause": str(heartbeat.get("cause")),
            "tilt_deg": as_float(heartbeat.get("tilt")), "vib_g": as_float(heartbeat.get("vib")),
            "peak_g": as_float(heartbeat.get("peak")), "tilt_limit": as_float(limits.get("tilt")),
            "vib_limit": as_float(limits.get("vib")), "impact_limit": as_float(limits.get("impact"))})

    def handle_event(self, dev_id, event_msg):
        event_name, cause = str(event_msg.get("event")), event_msg.get("cause")
        ack_s = None
        if event_name == "TRIP":
            self.last_trip_at[dev_id] = time.time()
        elif event_name == "ACK":
            self.last_trip_at.pop(dev_id, None)
            ack_s = as_float(event_msg.get("ackMs")) / 1000 if "ackMs" in event_msg else None
        self.record(dev_id, event_name, cause=cause, value=as_float(event_msg.get("value")),
                    limit=as_float(event_msg.get("limit")), ack_s=ack_s, detail=event_msg.get("detail"))

    def handle_ctrl(self, name, topic, data):
        """Controller heartbeats go to the timeline. Status changes and state changes are events;
        a SHUTDOWN within 60 s of a TRIP gives how long that controller took to confirm."""
        state = str(data.get("state"))
        if topic == "heartbeat":
            self.influx.write("controller", {"controller": name},
                              {"state": state, "state_code": CTRL_STATE_CODES.get(state, -1),
                               "progress": data.get("progress"), "reason": str(data.get("reason", ""))})
            if self.ctrl_states.get(name) == state:
                return
            self.ctrl_states[name] = state
        confirm_ms = None
        trip_at = self.last_trip_at.get(str(data.get("dev")))
        if state == "SHUTDOWN" and trip_at and time.time() - trip_at <= CONFIRM_WINDOW_S:
            confirm_ms = (time.time() - trip_at) * 1000
        self.record(name, f"CTRL_{state}", cause=data.get("cause"), confirm_ms=confirm_ms,
                    detail=data.get("reason") or None)

    def record(self, source, event, cause=None, value=None, limit=None, ack_s=None, confirm_ms=None, detail=None):
        """One event: to the log and to InfluxDB (the Grafana event log and counts)."""
        log.info("%s %s %s", source, event, " ".join(f"{key}={val}" for key, val in dict(
            cause=cause, value=value, limit=limit, ack_s=ack_s, confirm_ms=confirm_ms, detail=detail).items() if val is not None))
        self.influx.write("event", {"device": source, "event": event, "cause": cause or "NONE"},
                          {"value": value, "limit": limit, "ack_s": ack_s, "confirm_ms": confirm_ms,
                           "detail": None if detail is None else str(detail), "count": 1})


def main():
    logging.basicConfig(level=logging.INFO, format="%(levelname)-7s %(message)s")
    hub = Hub()
    signal.signal(signal.SIGINT, lambda *_: hub.stop_event.set())
    signal.signal(signal.SIGTERM, lambda *_: hub.stop_event.set())
    hub.run()


if __name__ == "__main__":
    main()
