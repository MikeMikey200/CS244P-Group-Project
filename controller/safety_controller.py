#!/usr/bin/env python3
"""Safety interlock equipment controller. Runs on each computer the ESP32 protects.

Runs a stand-in job while every ESP32 it depends on is healthy. TRIP: stop, report SHUTDOWN, exit 3.
No heartbeat for 3 s, or the ESP32 waiting for ACK: pause, and resume by itself.
Needs controller.env and ca.crt (from pi/add_controller.sh) next to this script.
"""
import json
import logging
import signal
import ssl
import sys
import threading
import time
from pathlib import Path

import paho.mqtt.client as mqtt

log = logging.getLogger("controller")
HEARTBEAT_TIMEOUT_S = 3.0     # pause after this long without an ESP32 heartbeat
RESUME_STABLE_S = 2.0         # every ESP32 must look healthy this long before resuming
EXIT_SAFETY_SHUTDOWN = 3
RUN_STATES = {"NORMAL", "WARNING"}
STATUS_EVERY_S = 10.0         # how often to print a status line


class EquipmentJob:
    """Stand-in for the equipment's real work: one step every 0.1 s on its own thread, only while permitted."""

    def __init__(self):
        self.progress = 0
        self.permitted = threading.Event()
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        while True:
            self.permitted.wait()
            time.sleep(0.1)
            if self.permitted.is_set():
                self.progress += 1   # one unit of real work would go here


class Device:
    """What we know about one ESP32."""

    def __init__(self, dev_id):
        self.id = dev_id
        self.state, self.cause = "UNKNOWN", ""
        self.readings = {}              # latest heartbeat: tilt, vib, peak
        self.last_heartbeat_at = None   # time.monotonic()
        self.online = None
        self.healthy_since = None
        self.seen_running = False       # seen NORMAL/WARNING since we started


class FixedNameContext(ssl.SSLContext):
    """Checks the broker's certificate under one fixed name (MQTT_TLS_NAME) whatever address we
    connect to, like the ESP32 does, so MQTT_HOST can be an IP that changes."""
    tls_name = ""

    def wrap_socket(self, sock, *args, **kwargs):
        if self.tls_name:
            kwargs["server_hostname"] = self.tls_name
        return super().wrap_socket(sock, *args, **kwargs)


class Controller:
    def __init__(self, settings, config_dir):
        self.name = settings["MQTT_USER"]
        self.host, self.port = settings["MQTT_HOST"], int(settings.get("MQTT_PORT", "8883"))
        self.topic_checkin, self.topic_status = f"ctrl/{self.name}/heartbeat", f"ctrl/{self.name}/status"
        self.lock = threading.Lock()
        self.devices = {dev_id.strip(): Device(dev_id.strip()) for dev_id in settings["PROTECTED_DEVICES"].split(",")}
        self.paused = True                     # start paused
        self.pause_reason = "no heartbeat yet"
        self.trip = None                       # (ESP32 id, cause, monotonic time it arrived)
        self.stop_event = threading.Event()
        self.job = EquipmentJob()

        context = FixedNameContext(ssl.PROTOCOL_TLS_CLIENT)
        context.tls_name = settings.get("MQTT_TLS_NAME", "")
        context.load_verify_locations(cafile=str(config_dir / settings.get("MQTT_CA_FILE", "ca.crt")))
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"ctrl-{self.name}")
        self.client.tls_set_context(context)
        self.client.username_pw_set(self.name, settings["MQTT_PASSWORD"])
        self.client.will_set(self.topic_status, self.status("OFFLINE"), qos=1, retain=True)
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        self.client.on_disconnect = lambda *args: self.stop_event.is_set() or log.warning("Lost the broker; reconnecting")

    def run(self):
        """Every 0.1 s: shut down on a trip, otherwise pause or resume; check in every second."""
        log.info("Controller '%s' protected by %s", self.name, ", ".join(self.devices))
        self.client.connect_async(self.host, self.port, keepalive=10)
        self.client.loop_start()
        next_checkin = next_status = time.monotonic()
        exit_code = 0
        while not self.stop_event.wait(0.1):
            if self.trip:
                exit_code = self.safety_shutdown()
                break
            self.supervise(time.monotonic())
            if time.monotonic() >= next_checkin:
                self.check_in()
                next_checkin += 1
            if time.monotonic() >= next_status:
                self.log_status()
                next_status += STATUS_EVERY_S
        self.job.permitted.clear()
        if exit_code != EXIT_SAFETY_SHUTDOWN:
            self.publish_and_wait(self.status("STOPPED"))
        self.client.disconnect()   # clean: no last will
        self.client.loop_stop()
        return exit_code

    def request_shutdown(self, dev_id, cause):
        """From an MQTT callback: stop the equipment at once; run() does the rest."""
        with self.lock:   # same lock as supervise(), so a resume can't slip in after this
            self.trip = self.trip or (dev_id, cause, time.monotonic())
            self.job.permitted.clear()

    def safety_shutdown(self):
        dev_id, cause, arrived_at = self.trip
        stop_ms = (time.monotonic() - arrived_at) * 1000
        log.warning("SHUTDOWN: %s tripped (%s); stopped at step %d, %.0f ms after the trip arrived",
                    dev_id, cause, self.job.progress, stop_ms)
        if not self.publish_and_wait(self.status("SHUTDOWN", dev=dev_id, cause=cause, progress=self.job.progress,
                                                 stopMs=round(stop_ms))):
            log.error("Could not report the shutdown (no broker connection)")
        log.warning("Exiting. Fix the problem, press ACK on %s, then start this script again.", dev_id)
        return EXIT_SAFETY_SHUTDOWN

    def publish_and_wait(self, payload, timeout=3.0):
        """Retained QoS 1 status; True once the broker confirms it."""
        if not self.client.is_connected():
            return False
        try:
            publish_info = self.client.publish(self.topic_status, payload, qos=1, retain=True)
            publish_info.wait_for_publish(timeout)
            return publish_info.is_published()
        except (RuntimeError, ValueError):
            return False

    def supervise(self, now):
        """Pause if any ESP32 is silent, offline or tripped; resume once all look healthy for 2 s."""
        problem = None
        with self.lock:
            for device in self.devices.values():
                if device.last_heartbeat_at is None or now - device.last_heartbeat_at > HEARTBEAT_TIMEOUT_S:
                    device_problem = f"{device.id}: no heartbeat"
                elif device.online is False:
                    device_problem = f"{device.id}: offline"
                elif device.state not in RUN_STATES:
                    device_problem = f"{device.id} is {device.state} ({device.cause}): waiting for ACK"
                else:
                    device_problem = None
                if device_problem:
                    problem = problem or device_problem
                    device.healthy_since = None
                elif device.healthy_since is None:
                    device.healthy_since = now
            stable = not problem and all(now - device.healthy_since >= RESUME_STABLE_S for device in self.devices.values())
            if self.trip:   # a trip that arrived meanwhile must never be resumed over
                return
            if problem and (not self.paused or problem != self.pause_reason):
                self.job.permitted.clear()
                log.warning("PAUSED: %s", problem)
                self.paused, self.pause_reason = True, problem
            elif stable and self.paused:
                self.paused = False
                self.job.permitted.set()
                log.info("RESUMED: every ESP32 is healthy")
            else:
                return
        self.check_in()

    def status(self, state, **extra):
        """ctrl/<name>/status payload."""
        return json.dumps({"state": state, "devices": list(self.devices), **extra})

    def check_in(self):
        payload = {"state": "PAUSED" if self.paused else "RUN", "reason": self.pause_reason if self.paused else "",
                   "devices": list(self.devices), "progress": self.job.progress}
        if self.client.is_connected():
            self.client.publish(self.topic_checkin, json.dumps(payload), qos=0)

    def on_connect(self, client, userdata, flags, reason_code, properties=None):
        if reason_code != 0:
            log.error("MQTT connect refused: %s (check controller.env)", reason_code)
            return
        log.info("Connected to the broker as '%s'", self.name)
        client.subscribe([(f"iot/{dev_id}/{topic}", 1) for dev_id in self.devices
                          for topic in ("heartbeat", "event", "status")])
        client.publish(self.topic_status, self.status("ONLINE"), qos=1, retain=True)

    def on_message(self, client, userdata, msg):
        try:   # an exception here would stop paho's thread
            _, dev_id, topic = msg.topic.split("/")
            device = self.devices[dev_id]
            text = msg.payload.decode(errors="replace")
            if topic == "status":
                with self.lock:
                    previous, device.online = device.online, text == "ONLINE"
                if previous != device.online:
                    log.info("%s: %s", dev_id, text)
            elif topic == "heartbeat":
                self.handle_heartbeat(device, json.loads(text))
            elif topic == "event":
                event_msg = json.loads(text)
                if event_msg.get("event") == "TRIP":
                    self.request_shutdown(dev_id, event_msg.get("cause"))   # react before logging
                details = " ".join(f"{key}={event_msg[key]}" for key in ("cause", "value", "limit", "detail", "ackMs")
                                   if key in event_msg)
                log.info("%s: event %s %s", dev_id, event_msg.get("event"), details)
        except Exception:
            log.exception("Bad message on %s", msg.topic)

    def handle_heartbeat(self, device, heartbeat):
        """TRIPPED by a hazard after we saw it running means we missed the TRIP event: shut down anyway.
        If it was already tripped when we started, we wait paused for ACK instead."""
        with self.lock:
            device.last_heartbeat_at = time.monotonic()
            previous_state = device.state
            device.state, device.cause = str(heartbeat.get("state")), str(heartbeat.get("cause"))
            device.readings = {key: heartbeat.get(key) for key in ("tilt", "vib", "peak")}
            if device.state in RUN_STATES:
                device.seen_running = True
            missed_trip = device.state == "TRIPPED" and device.cause != "BOOT" and device.seen_running
        if missed_trip:
            self.request_shutdown(device.id, device.cause)
        if device.state != previous_state:
            log.info("%s: %s -> %s", device.id, previous_state, device.state)

    def log_status(self):
        """One line every STATUS_EVERY_S: our state, job progress, and each ESP32's state and readings."""
        with self.lock:
            parts = [("PAUSED (" + self.pause_reason + ")" if self.paused else "RUNNING") + f" | job step {self.job.progress}"]
            for device in self.devices.values():
                readings = device.readings
                parts.append(f"{device.id}: {device.state} tilt {readings.get('tilt', '-')} deg, "
                             f"vib {readings.get('vib', '-')} g, impact {readings.get('peak', '-')} g")
        log.info("STATUS: " + " | ".join(parts))


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s", datefmt="%H:%M:%S")
    config_dir = Path(__file__).resolve().parent
    env_file = config_dir / "controller.env"
    if not env_file.is_file():
        log.error("%s not found: make it with pi/add_controller.sh on the Pi", env_file)
        return 1
    settings = {}
    for line in env_file.read_text().splitlines():
        key, equals_sign, value = line.strip().partition("=")
        if equals_sign and not key.startswith("#"):
            settings[key.strip()] = value.strip().strip("'\"")
    controller = Controller(settings, config_dir)
    signal.signal(signal.SIGINT, lambda *_: controller.stop_event.set())
    signal.signal(signal.SIGTERM, lambda *_: controller.stop_event.set())
    return controller.run()


if __name__ == "__main__":
    sys.exit(main())
