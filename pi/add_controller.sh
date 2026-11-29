#!/usr/bin/env bash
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
