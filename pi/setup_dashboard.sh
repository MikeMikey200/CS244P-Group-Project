#!/usr/bin/env bash
# Dashboard for the safety interlock, on the Pi: InfluxDB 2 stores what hub.py
# sends, and Grafana shows it at http://<pi>:3000 (dashboard "Safety Interlock").
#
# Run after setup.sh, as your normal user (it calls sudo itself):
#     pi/setup_dashboard.sh
#
# What it does:
#   * installs InfluxDB 2 and Grafana from their official apt repositories
#   * creates org "safety" and bucket "safety" (data kept 30 days)
#   * gives the hub a WRITE-only token and Grafana a READ-only token for that
#     bucket; the all-access admin token stays in /etc/influxdb/safety-admin.env
#   * turns on InfluxDB logging in the hub (/etc/safety-hub.env) and restarts it
#   * installs the Grafana data source and the dashboard (pi/grafana/)
# Safe to re-run: it reuses the existing InfluxDB setup and tokens, and
# re-installs the dashboard (so edits to pi/grafana/safety-dashboard.json land).
set -euo pipefail

cd "$(dirname "$0")"
PI_DIR="$(pwd)"
HUB_ENV=/etc/safety-hub.env
ADMIN_ENV=/etc/influxdb/safety-admin.env      # admin login + all-access token, root only
GRAFANA_PW_FILE=/etc/grafana/safety-admin-password
export INFLUX_HOST=http://localhost:8086

[ "$(id -u)" -ne 0 ] || { echo "Run as your normal user; the script calls sudo itself."; exit 1; }
sudo test -f "$HUB_ENV" || { echo "Run pi/setup.sh first."; exit 1; }

echo "== Adding the InfluxData and Grafana package sources"
sudo install -d -m 755 /etc/apt/keyrings
curl -fsSL https://repos.influxdata.com/influxdata-archive.key | sudo gpg --dearmor --yes -o /etc/apt/keyrings/influxdata.gpg
echo "deb [signed-by=/etc/apt/keyrings/influxdata.gpg] https://repos.influxdata.com/debian stable main" \
  | sudo tee /etc/apt/sources.list.d/influxdata.list > /dev/null
curl -fsSL https://apt.grafana.com/gpg.key | sudo gpg --dearmor --yes -o /etc/apt/keyrings/grafana.gpg
echo "deb [signed-by=/etc/apt/keyrings/grafana.gpg] https://apt.grafana.com stable main" \
  | sudo tee /etc/apt/sources.list.d/grafana.list > /dev/null

echo "== Installing InfluxDB 2 and Grafana"
sudo apt-get update -qq
sudo apt-get install -y influxdb2 influxdb2-cli grafana jq
# influxd runs as user influxdb and reads /etc/influxdb/config.toml, so the
# folder must stay readable (an earlier version of this script locked it to
# root, and InfluxDB then failed on the next start). The admin token file in
# it is protected by its own 600 permissions.
sudo install -d -m 755 /etc/influxdb
sudo chmod 755 /etc/influxdb
sudo systemctl enable --now influxdb
for _ in $(seq 1 30); do curl -fs "$INFLUX_HOST/health" > /dev/null && break; sleep 1; done

if curl -fs "$INFLUX_HOST/api/v2/setup" | jq -e '.allowed' > /dev/null; then
  echo "== First-time InfluxDB setup (org and bucket \"safety\", 30 days)"
  admin_pw="$(openssl rand -hex 12)"
  admin_token="$(openssl rand -hex 32)"
  influx setup --force --org safety --bucket safety --retention 30d \
    --username admin --password "$admin_pw" --token "$admin_token" > /dev/null
  printf 'INFLUX_ADMIN_USER=admin\nINFLUX_ADMIN_PASSWORD=%s\nINFLUX_ADMIN_TOKEN=%s\n' "$admin_pw" "$admin_token" \
    | sudo install -m 600 -o root -g root /dev/stdin "$ADMIN_ENV"
fi
admin_token="$(sudo sed -n 's/^INFLUX_ADMIN_TOKEN=//p' "$ADMIN_ENV")"
[ -n "$admin_token" ] || { echo "InfluxDB is already set up but $ADMIN_ENV is missing. Put INFLUX_ADMIN_TOKEN=<all-access token> in it and re-run."; exit 1; }
export INFLUX_TOKEN="$admin_token"
bucket_id="$(influx bucket list --org safety --name safety --json | jq -r '.[0].id')"

# The hub's token: write only, to the safety bucket. Reused if it's already in the hub's settings.
hub_token="$(sudo sed -n 's/^INFLUX_TOKEN=//p' "$HUB_ENV")"
if [ -z "$hub_token" ]; then
  echo "== Creating the hub's write-only token"
  hub_token="$(influx auth create --org safety --write-bucket "$bucket_id" --description "safety hub (write)" --json | jq -r '.token')"
fi
echo "== Turning on InfluxDB logging in the hub"
sudo sed -i '/^#\? *INFLUX_\(URL\|ORG\|BUCKET\|TOKEN\)=/d; /Uncomment to log to InfluxDB/d' "$HUB_ENV"
printf 'INFLUX_URL=http://localhost:8086\nINFLUX_ORG=safety\nINFLUX_BUCKET=safety\nINFLUX_TOKEN=%s\n' "$hub_token" \
  | sudo tee -a "$HUB_ENV" > /dev/null
sudo systemctl restart safety-hub

echo "== Grafana: data source (read-only token) and dashboard"
grafana_token=""
if sudo test -f /etc/grafana/provisioning/datasources/safety.yaml; then
  grafana_token="$(sudo sed -n 's/^ *token: *//p' /etc/grafana/provisioning/datasources/safety.yaml)"
fi
if [ -z "$grafana_token" ] || [ "$grafana_token" = "__GRAFANA_TOKEN__" ]; then
  grafana_token="$(influx auth create --org safety --read-bucket "$bucket_id" --description "grafana (read)" --json | jq -r '.token')"
fi
sed "s|__GRAFANA_TOKEN__|$grafana_token|" grafana/datasource.yaml \
  | sudo install -m 640 -o root -g grafana /dev/stdin /etc/grafana/provisioning/datasources/safety.yaml
sudo install -m 644 grafana/dashboards.yaml /etc/grafana/provisioning/dashboards/safety.yaml
sudo install -d -m 755 /var/lib/grafana/dashboards/safety
sudo install -m 644 grafana/safety-dashboard.json /var/lib/grafana/dashboards/safety/safety-dashboard.json
sudo systemctl enable grafana-server
sudo systemctl restart grafana-server

if ! sudo test -f "$GRAFANA_PW_FILE"; then
  for _ in $(seq 1 30); do curl -fs http://localhost:3000/api/health > /dev/null && break; sleep 1; done
  gpw="$(openssl rand -hex 8)"
  sudo grafana cli --homepath /usr/share/grafana --config /etc/grafana/grafana.ini admin reset-admin-password "$gpw" > /dev/null
  echo "$gpw" | sudo install -m 600 /dev/stdin "$GRAFANA_PW_FILE"
  sudo systemctl restart grafana-server
fi

cat <<INFO

Done.
  Grafana:   http://$(hostname -I | awk '{print $1}'):3000   (or http://$(hostname).local:3000)
             user admin, password: sudo cat $GRAFANA_PW_FILE
             Dashboards -> Safety Interlock -> Safety Interlock
  InfluxDB:  http://$(hostname -I | awk '{print $1}'):8086   (admin login in $ADMIN_ENV)
  The hub now writes every heartbeat and event to InfluxDB; check with
             journalctl -u safety-hub | grep -i influx
INFO
