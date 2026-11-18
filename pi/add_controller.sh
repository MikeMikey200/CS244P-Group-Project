#!/usr/bin/env bash
# Let one more machine run controller/safety_controller.py: a laptop or another
# computer that the ESP32 protects (the Pi itself is only the server).
# Run on the Pi, after setup.sh, as your normal user:
#
#     pi/add_controller.sh <name> <esp32-id>[,<esp32-id>...]
#     e.g.  pi/add_controller.sh laptop esp32-01
#
# <name> is the machine's controller name (also its MQTT login). The ESP32 ids
# are the devices whose trips shut it down.
# Makes ~/controller-<name>/ with controller.env (settings and the machine's own
# MQTT password) and ca.crt. Copy that folder to the machine, put
# controller/safety_controller.py in it, and run the script there.
# Re-running for the same name makes a new password (the old folder stops working).
# Removing a machine:  sudo mosquitto_passwd -D /etc/mosquitto/passwd <name>
#                      sudo systemctl reload mosquitto
set -euo pipefail

PASSWD=/etc/mosquitto/passwd
CTRL_LIST=/etc/mosquitto/controllers
CA=/etc/mosquitto/certs/ca.crt
TLS_NAME=safety-broker   # the broker certificate's name, as in setup.sh

[ "$(id -u)" -ne 0 ] || { echo "Run as your normal user; the script calls sudo itself."; exit 1; }
[ $# -eq 2 ] || { echo "usage: $0 <name> <esp32-id>[,<esp32-id>...]   e.g. $0 laptop esp32-01"; exit 1; }
name="$1"
devices="$2"
if [[ ! "$name" =~ ^[A-Za-z0-9_-]+$ || "$name" == hub ]]; then
  echo "Bad name '$name': use letters, digits, - and _ (and not 'hub')."; exit 1
fi
if [[ ! "$devices" =~ ^[A-Za-z0-9_-]+(,[A-Za-z0-9_-]+)*$ ]]; then
  echo "Bad ESP32 list '$devices': e.g. esp32-01 or esp32-01,esp32-02"; exit 1
fi
sudo test -f "$CA" || { echo "Run pi/setup.sh first."; exit 1; }
# Never replace the password of an ESP32 or the hub.
if sudo grep -q "^$name:" "$PASSWD" && ! sudo grep -qx "$name" "$CTRL_LIST"; then
  echo "'$name' is already an ESP32 or the hub. Pick another name."; exit 1
fi

pw="$(openssl rand -hex 16)"
sudo mosquitto_passwd -b "$PASSWD" "$name" "$pw"
sudo grep -qx "$name" "$CTRL_LIST" || echo "$name" | sudo tee -a "$CTRL_LIST" > /dev/null
# Load the new password without dropping anyone's connection.
sudo systemctl reload mosquitto 2>/dev/null || sudo systemctl restart mosquitto

out="$HOME/controller-$name"
mkdir -p "$out"
chmod 700 "$out"
cp "$CA" "$out/ca.crt"
( umask 077
  cat > "$out/controller.env" <<EOF
# Settings for safety_controller.py on '$name'. Holds its MQTT password:
# don't commit or share this file.
# MQTT_HOST is the Pi's IP. When it changes (another network, a phone hotspot),
# update it here; the certificate is checked under MQTT_TLS_NAME, so any IP works.
MQTT_HOST=$(hostname -I | awk '{print $1}')
MQTT_TLS_NAME=$TLS_NAME
MQTT_PORT=8883
MQTT_USER=$name
MQTT_PASSWORD=$pw
MQTT_CA_FILE=ca.crt
PROTECTED_DEVICES=$devices
EOF
)

cat <<EOF

Made $out  (controller.env + ca.crt) for '$name', shut down by: $devices

On '$name':
  1. Copy the folder there, e.g. from that machine:   scp -r $(id -un)@$(hostname).local:$out ~/
  2. Put controller/safety_controller.py in it.
  3. pip install paho-mqtt        (on a Raspberry Pi: sudo apt install python3-paho-mqtt)
  4. python3 safety_controller.py
EOF
