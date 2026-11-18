# Smart Equipment Safety Interlock

CS244P Fall 2026, Group 13

An ESP32 mounted on a piece of equipment watches for **tilt, shaking and impacts**. When it senses a hazard it
**locks the equipment out** (buzzer, flashing red LED, the cause on its screen) and tells every
computer that depends on it to **shut down**. A Raspberry Pi 5 relays the messages and keeps the record. Only a person
pressing **ACK** on the device, once conditions are safe again, can reset it.

## How it works

```
                                Raspberry Pi 5
                       ┌──────────────────────────────┐
   ESP32 ─────────────►│  Mosquitto (MQTT broker)     │◄──────────── laptop   safety_controller.py
   sensor, buttons,    │  TLS only, port 8883         │◄──────────── desktop  safety_controller.py
   LEDs, buzzer, OLED  │                              │◄──────────── ...      (any number)
                       │  hub.py: logs everything,    │
                       │  sends the ESP32 its limits  │
                       └──────────────────────────────┘
```

Every device opens a connection **to** the broker on the Pi, and the broker passes messages between them (MQTT
publish/subscribe). The Pi never connects out to the laptops, so it needs no laptop addresses, and the laptops need no
open ports.

**A normal run:**

1. The ESP32 reads its MPU-6050 accelerometer/gyro 200 times a second and computes **tilt** from upright, **vibration**
   (RMS over 1-second windows) and **impact** (acceleration with gravity removed).
2. Each protected computer runs `safety_controller.py`. It checks in every second, and runs its job (a stand-in for
   the equipment's real work) only while every ESP32 it depends on is healthy.
3. A reading stays over its limit for its minimum time, so the ESP32 **trips**. The buzzer sounds, the red LED flashes,
   and a `TRIP` message goes out.
4. The broker delivers that `TRIP` to every controller at once. Each one stops its job, saves its progress, reports
   `SHUTDOWN`, and exits with code 3. The hub logs how many milliseconds each one took.
5. The operator fixes the problem and presses **ACK** on the ESP32. ACK only works after readings have been normal for
   2 seconds. There is no way to reset a trip over the network.
6. The operator starts the controllers again, and their jobs continue from the saved checkpoint.

**Fail-safe by design:**

- The ESP32 **starts tripped** after every power-up or reboot, and waits for ACK.
- A missing or frozen sensor trips it. Watchdogs reboot hung firmware, which lands back in the tripped state.
- Every safety decision is made on the ESP32 itself. Losing Wi-Fi or the Pi never disables protection.
- A controller that can't hear its ESP32 for 3 s **pauses** its job and resumes by itself when the link is back.
  Network problems need nobody; a real hazard always needs a person.

## What's in this repository

**ESP32 firmware** (PlatformIO, Arduino framework)

| File | What it does |
|---|---|
| `platformio.ini` | Board, libraries, serial monitor settings |
| `src/main.cpp` | `setup()`, `loop()` and the watchdogs. Its header is an overview of the whole firmware |
| `src/config.h` | Firmware version, pins, and every timing and tuning constant |
| `src/types.h` | Device states, trip causes, events, 3-D vector math, the shared `Snapshot` |
| `src/safety.cpp/.h` | The safety task, every 5 ms: sensor, trip detection, buttons, LEDs, buzzer |
| `src/mpu6050.cpp/.h` | MPU-6050 driver (I2C registers) |
| `src/network.cpp/.h` | Wi-Fi, MQTT over TLS, heartbeats, events, limits from the hub |
| `src/controllers.cpp/.h` | The computers that checked in and depend on this ESP32 (it shows up to 8; any number still get its trips) |
| `src/shared.cpp/.h` | The only data the safety task and `loop()` share |
| `src/settings.cpp/.h` | Trip limits and the upright reference, saved in flash |
| `src/oled.cpp/.h` | Status screen |
| `src/console.cpp/.h` | Serial console commands |
| `include/iot_*.h` | IoT@UCI kit pin map and helpers (course starter code) |
| `include/secrets.example.h` | Template for `include/secrets.h`: Wi-Fi, broker address, device password, CA certificate |

The firmware runs two FreeRTOS tasks. The **safety task** (high priority, every 5 ms) never touches the network.
**`loop()`** handles Wi-Fi, MQTT, the screen and the console. They share data only through `shared.h`, so a slow
network call can never delay a trip.

**Raspberry Pi**

| File | What it does |
|---|---|
| `pi/setup.sh` | One-time setup: Mosquitto with TLS, a private certificate authority, logins, and the hub service |
| `pi/add_controller.sh` | Creates a login for one more protected computer |
| `pi/setup_dashboard.sh` | Installs InfluxDB 2 and Grafana on the Pi, gives the hub a write-only token and Grafana a read-only one, and loads the dashboard |
| `pi/grafana/` | The Grafana dashboard (`safety-dashboard.json`) and its data source and provisioning files |
| `pi/hub.py` | The data hub. Logs every ESP32 and controller, sends trip limits, measures ACK and shutdown times |
| `pi/safety-hub.service` | systemd unit template for the hub (starts on boot, restarts on crash) |
| `pi/mosquitto/safety.conf` | Broker settings: TLS only on port 8883, login required |
| `pi/mosquitto/acl` | What each login may publish and read |

**Protected computers**

| File | What it does |
|---|---|
| `controller/safety_controller.py` | Runs on each computer the interlock protects. Checks in, runs, pauses, or shuts down its job |

**Never committed** (in `.gitignore`): `include/secrets.h`, `controller/controller.env`, `controller/ca.crt`,
`controller-*/` folders, and the `safety_data/` log folders.

## Hardware

ESP32 DevKit V1 with the IoT@UCI kit. Pin numbers come from `include/iot_pins.h`.

| Part | Pin | Role |
|---|---|---|
| MPU-6050 accelerometer + gyro | I2C SDA 21, SCL 22, address 0x68 | Tilt, vibration, impact |
| BMP280 (optional) | I2C, address 0x76 | Enclosure temperature |
| Red / yellow / green LEDs | GPIO 2 / 4 / 15 | Status (see below) |
| Passive buzzer | GPIO 27 | Alarm while tripped |
| Button 1 | GPIO 32 | **ACK** (reset a trip) |
| Button 2 | GPIO 33 | Manual **E-stop** |
| SSD1306 SPI OLED | CS 5, DC 16, RST 17 | Status screen |

## MQTT topics

`<id>` is the ESP32's `DEVICE_ID`; `<name>` is a controller's login name.

| Topic | From → to | What |
|---|---|---|
| `iot/<id>/heartbeat` | ESP32 → hub, controllers | Every second: state, readings, controller counts, limits |
| `iot/<id>/event` | ESP32 → hub, controllers | `BOOT`, `TRIP` (= shut down), `ACK`, `WARNING`, ... |
| `iot/<id>/status` | ESP32 → all | `ONLINE` / `OFFLINE` (retained; the broker sends `OFFLINE` if the ESP32 vanishes) |
| `iot/<id>/config` | hub → ESP32 | Trip limits as JSON (retained) |
| `ctrl/<name>/heartbeat` | controller → ESP32s, hub | Every second: `RUN` or `PAUSED` (and why) |
| `ctrl/<name>/status` | controller → ESP32s, hub | `ONLINE`, `SHUTDOWN`, `STOPPED`, or `OFFLINE` (its last will) |

## Setup

### 1. Raspberry Pi (once)

Use Raspberry Pi OS (Bookworm or Trixie), on the same network as everything else.

1. Get this repository onto the Pi. Use `git clone` if the Pi has GitHub access, or copy it from your computer:
   ```
   git archive HEAD | ssh <user>@<pi-hostname>.local 'mkdir -p ~/CS244P-Group-Project && tar -x -C ~/CS244P-Group-Project'
   ```
2. On the Pi, as your normal user (the script asks for `sudo` itself):
   ```
   ~/CS244P-Group-Project/pi/setup.sh esp32-01
   ```
   It installs Mosquitto, creates the certificates and logins, and starts the `safety-hub` service. It then prints
   **the ESP32's password**, **the CA certificate**, and the Pi's IP address. Keep them for step 2.

### 2. ESP32

1. Copy `include/secrets.example.h` to `include/secrets.h` and fill it in:
   - `WIFI_SSID`, `WIFI_PASSWORD`: a **2.4 GHz** network; the ESP32 has no 5 GHz.
   - `MQTT_BROKER`: the Pi's IP address.
   - `DEVICE_ID`: the name given to `setup.sh`, e.g. `esp32-01`.
   - `MQTT_PASSWORD` and `MQTT_CA_CERT`: from the `setup.sh` output. The certificate is also at
     `/etc/mosquitto/certs/ca.crt` on the Pi.
2. Build and flash with the PlatformIO toolbar in VS Code, or `pio run -t upload`.
3. In the serial monitor (115200 baud) you should see `[WIFI] connected` and `[MQTT] connecting to ... ok`.

### 3. Each protected computer

1. On the Pi, create a login for that computer. Use a different name for each computer:
   ```
   ~/CS244P-Group-Project/pi/add_controller.sh laptop esp32-01
   ```
   This makes `~/controller-laptop/` on the Pi, containing `controller.env` (its settings and password) and `ca.crt`.
2. Put those two files in the same folder as `safety_controller.py` (in this repository, that's `controller/`).
3. On that computer, install the one library and run it:
   ```
   pip install paho-mqtt
   python3 safety_controller.py        # Windows: python safety_controller.py
   ```

Each computer needs **its own** login. Two computers using the same one keep disconnecting each other. The computer
must be on the same network as the Pi, and should not go to sleep while it runs: a sleeping computer stops checking in
and shows as lost. On a Mac, `caffeinate -i python3 safety_controller.py` keeps it awake.

## Using it

**LEDs**

Only one LED is on at a time: the most important state, from the top of this table down.

| LED | Meaning |
|---|---|
| Red flashing | Tripped: equipment locked out, not safe to reset yet |
| Red steady | Tripped, but conditions are safe now: press ACK |
| Yellow steady | Early warning: a reading is near its limit |
| Yellow slow blink | No controller has checked in, one stopped checking in without saying it shut down, or the broker is unreachable |
| Green steady | Normal |

**Buttons:** button 1 = **ACK**, button 2 = **E-stop**. If ACK is pressed while it's not yet safe, the OLED shows
`NOT SAFE` and the reason.

**OLED:** device and state; trip cause with value/limit (`>> VIB 0.62/0.50`), or during a warning the reading closest to its limit (`!! TILT 18.20/25.00`); tilt, vibration and impact against their limits; what to do
next; Wi-Fi, MQTT and controllers (`Ctl:2/3` = 2 of 3 checking in; after a trip, `Off:2/3` = 2 of 3 confirmed shut
down); temperature and trip count.

**Serial console** (115200 baud): `HELP`, `STATUS`, `LIMITS`, `CAL` (take the current orientation as upright),
`TRIP` (manual trip), `READ ACCEL`, `READ TEMP`.

**Moving to another network without reflashing** (e.g. a phone hotspot): in the serial console, type
`SET WIFI <name>`, `SET PASS <password>` and `SET BROKER <Pi's IP>`. They're saved in the ESP32's flash and it
reconnects straight away. `NET` shows what's in use (the password is never printed), and `FORGET` goes back to
`include/secrets.h`. If Wi-Fi won't connect, the console prints the reason: 201 means the network wasn't found
(names are case-sensitive, and it must be 2.4 GHz), and 15/202/204 usually mean a wrong password. Opening the serial port can reset the board, which restarts it
tripped. To avoid that, run `pio device monitor --rts 0 --dtr 0`.

**Controller exit codes:** `0` stopped with Ctrl-C, `1` setup problem, `3` safety shutdown.

## Trip limits

The limits live on the Pi in `pi/device_limits.json`, which the hub creates on first start. Edit and save it, and
the hub sends the new limits within 2 seconds. No reflashing is needed. The ESP32 range-checks them and keeps them in
flash. A `"default"` entry applies to every ESP32, and an entry per ESP32 overrides only the keys it lists.

| Key | Default | Allowed | Meaning |
|---|---|---|---|
| `tiltLimitDeg` | 25 | 2 – 90 | Trip when tilt from upright exceeds this... |
| `tiltHoldMs` | 1000 | 0 – 10000 | ...for this many milliseconds |
| `vibLimitG` | 0.5 | 0.02 – 4 | Trip when the 1-second vibration RMS (g) exceeds this... |
| `vibWindows` | 3 | 1 – 30 | ...for this many 1-second windows in a row |
| `impactLimitG` | 2.5 | 0.5 – 7.5 | Trip when acceleration minus gravity (g) exceeds this... |
| `impactSamples` | 2 | 1 – 20 | ...for this many 5 ms samples in a row |
| `warnFraction` | 0.7 | 0.3 – 0.99 | Early warning above this fraction of any limit |

The keys and ranges are defined twice, in `src/settings.h` (`LIMIT_FIELDS`) and in `pi/hub.py` (`DEFAULT_LIMITS`,
`LIMIT_RANGES`). Keep the two in step.

## Monitoring and logs

| What | Where / how |
|---|---|
| Hub, live | `ssh <pi> journalctl -u safety-hub -f` |
| Every event (trips, ACKs, shutdowns, lost heartbeats) | `pi/safety_data/events.jsonl` on the Pi, one JSON object per line |
| Hub log, kept across reboots | `pi/safety_data/hub.log` on the Pi |
| Controller log and job checkpoint | `safety_data/` next to `safety_controller.py` |
| Every MQTT message | on the Pi: `mosquitto_sub -h localhost -p 8883 --cafile /etc/mosquitto/certs/ca.crt -u hub -P '<MQTT_PASSWORD from /etc/safety-hub.env>' -t 'iot/#' -t 'ctrl/#' -v` |

**Grafana dashboard.** Run `pi/setup_dashboard.sh` on the Pi once (after `setup.sh`). It installs InfluxDB 2 and
Grafana, turns on the hub's InfluxDB logging, and loads the dashboard. Then open `http://<pi>:3000` (user `admin`, password
in `/etc/grafana/safety-admin-password` on the Pi) and go to Dashboards → Safety Interlock. It shows the ESP32's state,
trips, average time to ACK, how fast computers confirm a shutdown, heartbeat losses, tilt, vibration and impact against
their limits, state timelines for the ESP32 and each computer, trips by cause, recent events, and Wi-Fi signal,
temperature and safety-loop timing. The hub writes three measurements: `heartbeat` (readings and state per ESP32),
`event` (trips, ACKs, shutdowns) and `controller` (each computer's state). Data is kept for 30 days.

![The Grafana dashboard during a test trip](pi/grafana/screenshot-test.png)

## Security

- **Encrypted only.** The broker listens on TLS port 8883 and nowhere else. Its certificate comes from a private CA
  made by `setup.sh`. The ESP32 and the controllers check it under the name `safety-broker` (`MQTT_TLS_NAME` in
  `controller.env`), so they can connect to whatever IP the Pi has. Without `MQTT_TLS_NAME`, a controller checks it
  against `MQTT_HOST`, which then has to be the Pi's IP at setup time or `<hostname>.local`.
- **A login per device.** Anonymous access is off. The ACL (`pi/mosquitto/acl`) lets each login publish only under its
  own name, so nothing can pose as another ESP32 or controller. Only the hub can change limits, and nothing can reset a
  trip remotely.
- **No secrets in git.** Passwords live in `include/secrets.h`, `controller.env` and `/etc/safety-hub.env`.
- **Removing a computer's access:** on the Pi, run
  `sudo mosquitto_passwd -D /etc/mosquitto/passwd <name> && sudo systemctl reload mosquitto`.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| Controller: `MQTT_PASSWORD is not set` | `controller.env` isn't next to `safety_controller.py`, or was renamed in transit (e.g. to `controller.env.txt` on Windows) |
| Controller prints its first line, then nothing but a summary each minute | It can't reach the Pi: different network, or the Pi's IP changed. Put the Pi's current IP in `MQTT_HOST` in `controller.env`, with `MQTT_TLS_NAME=safety-broker` |
| Controller: `certificate verify failed: IP address mismatch` or `Hostname mismatch` | `MQTT_HOST` isn't a name in the broker's certificate. Add `MQTT_TLS_NAME=safety-broker` to `controller.env` |
| `<pi>.local` reaches the wrong machine | Another device on the network has the same name, so the Pi renamed itself (e.g. `KL23-2.local`). Use the Pi's IP with `MQTT_TLS_NAME` |
| Controller: `MQTT connect refused` | Wrong password, or the login was removed |
| ESP32: `TLS failed` | `MQTT_CA_CERT` in `secrets.h` doesn't match the Pi's CA, or the wrong port |
| ESP32: `failed (rc=4)` or `rc=5` | `DEVICE_ID` / `MQTT_PASSWORD` in `secrets.h` don't match a login made by `setup.sh` |
| ESP32 never joins Wi-Fi | A 5 GHz network, or a wrong SSID or password |
| `setup.sh`: `Unable to locate package mosquitto` | The Pi's apt package lists are broken, e.g. after a power cut. Run `sudo rm /var/lib/apt/lists/deb.debian.org_*`, then run `setup.sh` again |
| Controllers all paused, ESP32 red LED on, no beeping | The ESP32 rebooted. It always starts tripped: press ACK |
