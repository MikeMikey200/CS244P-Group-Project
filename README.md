# Smart Equipment Safety Interlock

CS244P Fall 2026, Group 13

An ESP32 mounted on a piece of equipment watches for **tilt, shaking and impacts**. When it senses a hazard it
**locks the equipment out** (buzzer, flashing red LED, the cause on its screen) and tells every computer that depends
on it to **shut down**. A Raspberry Pi 5 relays the messages and records them for a Grafana dashboard. Only a person
pressing **ACK** on the device, once conditions are safe again, can reset it.

## How it works

```
                                Raspberry Pi 5
                       ┌──────────────────────────────┐
   ESP32 ─────────────►│  Mosquitto (MQTT broker)     │◄──────────── laptop   safety_controller.py
   sensor, buttons,    │  TLS only, port 8883         │◄──────────── desktop  safety_controller.py
   LEDs, buzzer, OLED  │                              │◄──────────── ...      (any number)
                       │  hub.py → InfluxDB → Grafana │
                       └──────────────────────────────┘
```

Every device opens a connection **to** the broker on the Pi, and the broker passes messages between them (MQTT
publish/subscribe).

1. The ESP32 reads its MPU-6050 accelerometer/gyro 200 times a second and computes **tilt** from upright, **vibration**
   (RMS over 1-second windows) and **impact** (acceleration with gravity removed).
2. Each protected computer runs `safety_controller.py`. It checks in every second and runs its job (a stand-in for
   the equipment's real work) only while every ESP32 it depends on is healthy.
3. A reading stays over its limit for its minimum time, so the ESP32 **trips**: buzzer, flashing red LED, and a
   `TRIP` message.
4. The broker delivers that `TRIP` to every controller at once. Each one stops its job, reports `SHUTDOWN`, and exits
   with code 3. The hub records how many milliseconds each one took.
5. The operator fixes the problem and presses **ACK**, which only works after readings have been normal for 2 s.
   There is no way to reset a trip over the network. Then the controllers are started again.

**Fail-safe:** the ESP32 starts tripped after every power-up, a missing or frozen sensor trips it, and a watchdog
reboots hung firmware into the tripped state. Every safety decision is made on the ESP32, so losing Wi-Fi or the Pi
never disables protection. A controller that can't hear its ESP32 for 3 s pauses its job and resumes by itself.

## What's in this repository

| File | What it does |
|---|---|
| `platformio.ini` | ESP32 board, libraries, serial monitor settings |
| `src/main.cpp` | `setup()`, `loop()`, the watchdog and the `CAL` console command |
| `src/safety.cpp` | The safety task, every 5 ms: sensor, trip detection, buttons, LEDs, buzzer. It never touches the network |
| `src/network.cpp` | Wi-Fi, MQTT over TLS, heartbeats and events |
| `src/shared.cpp` | The only data the safety task and `loop()` share, and the upright reference in flash |
| `src/mpu6050.cpp` | MPU-6050 driver (I2C registers) |
| `src/oled.cpp` | Status screen |
| `include/config.h` | Pins, **trip limits**, and every timing constant |
| `include/*.h` | Headers for the files above, and `iot_*.h`: the IoT@UCI kit pin map and helpers (course starter code) |
| `include/secrets.example.h` | Template for `include/secrets.h`: Wi-Fi, broker address, device password, CA certificate |
| `pi/setup.sh` | One-time Pi setup: Mosquitto with TLS, a private certificate authority, logins, and the hub service |
| `pi/add_controller.sh` | Creates a login for one more protected computer |
| `pi/setup_dashboard.sh` | Installs InfluxDB 2 and Grafana and loads the dashboard (`pi/grafana/`) |
| `pi/hub.py` | Sends every heartbeat and event to InfluxDB; measures ACK and shutdown times and lost heartbeats |
| `pi/safety-hub.service` | systemd unit for the hub (starts on boot, restarts on crash) |
| `pi/mosquitto/` | Broker settings (TLS only, login required) and what each login may publish and read |
| `controller/safety_controller.py` | Runs on each protected computer |

Never committed: `include/secrets.h`, `controller/controller.env`, `controller/ca.crt`, `controller-*/`.

## Hardware

ESP32 DevKit V1 with the IoT@UCI kit (pins from `include/iot_pins.h`): MPU-6050 on I2C (SDA 21, SCL 22, 0x68);
red/yellow/green LEDs on GPIO 2/4/15; passive buzzer on 27; button 1 (GPIO 32) = **ACK**; button 2 (GPIO 33) =
**E-stop**; SSD1306 SPI OLED on CS 5, DC 16, RST 17.

## MQTT topics

| Topic | From → to | What |
|---|---|---|
| `iot/<id>/heartbeat` | ESP32 → hub, controllers | Every second: state, cause, tilt, vibration, impact peak, limits |
| `iot/<id>/event` | ESP32 → hub, controllers | `BOOT`, `TRIP` (= shut down), `ACK`, `WARNING`, `CALIBRATED` |
| `iot/<id>/status` | ESP32 → all | `ONLINE` / `OFFLINE` (retained; the broker sends `OFFLINE` if the ESP32 vanishes) |
| `ctrl/<name>/heartbeat` | controller → hub | Every second: `RUN` or `PAUSED` (and why) |
| `ctrl/<name>/status` | controller → hub | `ONLINE`, `SHUTDOWN`, `STOPPED`, or `OFFLINE` (its last will) |

## Setup

**1. Raspberry Pi (once).** Copy this repository to the Pi
(`git archive HEAD | ssh <user>@<pi>.local 'mkdir -p ~/CS244P-Group-Project && tar -x -C ~/CS244P-Group-Project'`),
then run `~/CS244P-Group-Project/pi/setup.sh esp32-01` as your normal user. It prints the ESP32's password, the CA
certificate and the Pi's IP. Then run `pi/setup_dashboard.sh` for InfluxDB and Grafana.

**2. ESP32.** Copy `include/secrets.example.h` to `include/secrets.h` and fill it in: a **2.4 GHz** Wi-Fi network,
the Pi's IP as `MQTT_BROKER`, `DEVICE_ID` (the name given to `setup.sh`), and `MQTT_PASSWORD` and `MQTT_CA_CERT` from
the `setup.sh` output. Flash with `pio run -t upload`.

**3. Each protected computer.** On the Pi, run `pi/add_controller.sh laptop esp32-01` (a different name per
computer). Put `controller.env` and `ca.crt` from `~/controller-laptop/` next to `safety_controller.py`, then
`pip install paho-mqtt` and `python3 safety_controller.py`. If the Pi's IP changes, update `MQTT_HOST` in
`controller.env`.

## Using it

| LED | Meaning |
|---|---|
| Red flashing | Tripped: equipment locked out, not safe to reset yet |
| Red steady | Tripped, but conditions are safe now: press ACK |
| Yellow steady | Early warning: a reading is above 70% of its limit |
| Yellow slow blink | The broker is unreachable |
| Green steady | Normal |

The **OLED** shows the device and state, the trip cause with value/limit, tilt, vibration and impact against their
limits, what to do next (`Press ACK to reset` or `Wait:` and the reason), and Wi-Fi/MQTT status.

**Serial console** (115200 baud): `CAL` takes the current orientation as upright.

**Trip limits** are in `include/config.h` (tilt 25° for 1 s, vibration 0.5 g RMS for 3 windows, impact 2.5 g for 2
samples, warning at 70%). Change them there and reflash.

**Controller exit codes:** `0` stopped with Ctrl-C, `1` no `controller.env`, `3` safety shutdown.

## Monitoring

- Hub log: `ssh <pi> journalctl -u safety-hub -f`
- Grafana: `http://<pi>:3000` (user `admin`, password in `/etc/grafana/safety-admin-password` on the Pi), Dashboards →
  Safety Interlock. It shows the ESP32's state, trips, average time to ACK, how fast computers confirm a shutdown,
  heartbeat losses, tilt, vibration and impact against their limits, a state timeline for the ESP32 and each
  computer, and recent events. Data is kept for 30 days.

![The Grafana dashboard during a test trip](pi/grafana/screenshot-test.png)

## Security

- **Encrypted only.** The broker listens on TLS port 8883 and nowhere else, with a certificate from a private CA
  made by `setup.sh`. The ESP32 and controllers verify it under the name `safety-broker`, whatever the Pi's IP is.
- **A login per device**, no anonymous access. The ACL lets each login publish only under its own name, so nothing
  can pose as another ESP32 or controller, and nothing can reset a trip remotely.
- **No secrets in git.** Passwords live in `include/secrets.h`, `controller.env` and `/etc/safety-hub.env`.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| Controller prints its first line and then only `PAUSED: no heartbeat` | It can't reach the Pi (other network, or the Pi's IP changed: update `MQTT_HOST`), or the ESP32 is offline |
| Controller: `MQTT connect refused` | Wrong password in `controller.env`, or the login was removed |
| ESP32: `TLS failed` | `MQTT_CA_CERT` or `MQTT_BROKER` in `secrets.h` doesn't match the Pi |
| ESP32: `login failed (rc=4)` or `rc=5` | `DEVICE_ID` / `MQTT_PASSWORD` in `secrets.h` don't match a login made by `setup.sh` |
| ESP32 never joins Wi-Fi | A 5 GHz network, or a wrong SSID or password |
| Controllers all paused, red LED on, no beeping | The ESP32 rebooted. It always starts tripped: press ACK |
