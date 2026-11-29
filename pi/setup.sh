#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"
PI_DIR="$(pwd)"
RUN_USER="$(id -un)"
ENV_FILE=/etc/safety-hub.env
PASSWD=/etc/mosquitto/passwd
CTRL_LIST=/etc/mosquitto/controllers   # names made by add_controller.sh
CERTS=/etc/mosquitto/certs
TLS_NAME=safety-broker   # must match TLS_SERVER_NAME in include/config.h

[ "$(id -u)" -ne 0 ] || { echo "Run as your normal user; the script calls sudo itself."; exit 1; }
[ $# -ge 1 ] || { echo "usage: $0 <esp32-id> [<esp32-id> ...]   e.g. $0 esp32-01"; exit 1; }
for d in "$@"; do
  if [[ ! "$d" =~ ^[A-Za-z0-9_-]+$ || "$d" == hub ]]; then
    echo "Bad device id '$d': use letters, digits, - and _ (and not 'hub')."; exit 1
  fi
  if sudo test -f "$CTRL_LIST" && sudo grep -qx "$d" "$CTRL_LIST"; then
    echo "'$d' is already a controller's name. ESP32 ids and controller names must differ."; exit 1
  fi
done

echo "== Installing packages"
sudo apt-get update -qq
sudo apt-get install -y mosquitto mosquitto-clients python3-paho-mqtt openssl

if ! sudo test -f "$CERTS/server.crt"; then
  echo "== Creating a private CA and the broker's TLS certificate"
  work="$(mktemp -d)"
  trap 'rm -rf "$work"' EXIT
  # Names the certificate is valid for. The ESP32 checks TLS_NAME; controllers
  # connect to this Pi's IP or <hostname>.local; the hub connects to localhost.
  san="DNS:$TLS_NAME,DNS:localhost,IP:127.0.0.1,DNS:$(hostname),DNS:$(hostname).local"
  for ip in $(hostname -I); do san="$san,IP:$ip"; done
  openssl ecparam -name prime256v1 -genkey -noout -out "$work/ca.key"
  openssl req -x509 -new -key "$work/ca.key" -sha256 -days 3650 \
    -subj "/CN=Safety Interlock CA" -addext "keyUsage=critical,keyCertSign,cRLSign" -out "$work/ca.crt"
  openssl ecparam -name prime256v1 -genkey -noout -out "$work/server.key"
  openssl req -new -key "$work/server.key" -subj "/CN=$TLS_NAME" -out "$work/server.csr"
  printf '%s\n' "subjectAltName=$san" "basicConstraints=critical,CA:FALSE" \
    "keyUsage=critical,digitalSignature" "extendedKeyUsage=serverAuth" \
    "subjectKeyIdentifier=hash" "authorityKeyIdentifier=keyid,issuer" > "$work/ext"
  openssl x509 -req -in "$work/server.csr" -CA "$work/ca.crt" -CAkey "$work/ca.key" \
    -CAcreateserial -sha256 -days 825 -extfile "$work/ext" -out "$work/server.crt"
  sudo mkdir -p "$CERTS"
  sudo install -m 644 "$work/ca.crt" "$work/server.crt" "$CERTS/"
  sudo install -m 600 -o mosquitto -g mosquitto "$work/server.key" "$CERTS/server.key"
  # ca.key is deleted with $work, so nobody can sign another certificate with this CA.
fi

echo "== Configuring Mosquitto"
sudo install -m 644 mosquitto/safety.conf /etc/mosquitto/conf.d/safety.conf
sudo install -m 640 -o mosquitto -g mosquitto mosquitto/acl /etc/mosquitto/acl
sudo touch "$PASSWD" "$CTRL_LIST"

# The hub's password lives only in $ENV_FILE (root-only, outside git).
if sudo test -f "$ENV_FILE"; then
  HUB_PW="$(sudo sed -n 's/^MQTT_PASSWORD=//p' "$ENV_FILE")"
else
  HUB_PW="$(openssl rand -hex 16)"
  sudo install -m 600 /dev/null "$ENV_FILE"
  sudo tee "$ENV_FILE" > /dev/null <<EOF
# Settings for hub.py, read by systemd. Not in git.
MQTT_USER=hub
MQTT_PASSWORD=$HUB_PW
EOF
fi
sudo mosquitto_passwd -b "$PASSWD" hub "$HUB_PW"

echo
echo "== Device passwords: put each one in that ESP32's include/secrets.h as MQTT_PASSWORD"
for d in "$@"; do
  pw="$(openssl rand -hex 16)"
  sudo mosquitto_passwd -b "$PASSWD" "$d" "$pw"
  printf '   %-16s %s\n' "$d" "$pw"
done
echo
sudo chown mosquitto:mosquitto "$PASSWD"
sudo chmod 600 "$PASSWD"
sudo systemctl restart mosquitto

echo "== Installing the hub service"
sed -e "s|__USER__|$RUN_USER|g" -e "s|__DIR__|$PI_DIR|g" safety-hub.service \
  | sudo tee /etc/systemd/system/safety-hub.service > /dev/null
sudo systemctl daemon-reload
sudo systemctl enable safety-hub
sudo systemctl restart safety-hub

cat <<EOF

== For each ESP32's include/secrets.h
#define MQTT_BROKER    "$(hostname -I | awk '{print $1}')"
#define MQTT_PORT      8883
(plus that device's DEVICE_ID and MQTT_PASSWORD from above)
static const char MQTT_CA_CERT[] = R"PEM(
$(cat "$CERTS/ca.crt")
)PEM";

Done.
  Next, for each machine that runs the controller:   $PI_DIR/add_controller.sh <name> <esp32-id>
  Then, for the Grafana dashboard:  $PI_DIR/setup_dashboard.sh
  Live log:   journalctl -u safety-hub -f
  Watch all MQTT traffic:
    mosquitto_sub -h localhost -p 8883 --cafile $CERTS/ca.crt -u hub -P '<MQTT_PASSWORD from $ENV_FILE>' -t 'iot/#' -t 'ctrl/#' -v
EOF
