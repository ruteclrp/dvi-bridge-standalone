#!/usr/bin/env bash
set -e

REPO="ruteclrp/dvi-bridge-standalone"
BASE="/home/dviha/dvi-bridge"
CURRENT_VERSION=$(cat "$BASE/current/VERSION" 2>/dev/null || echo "none")

# Detect what's currently installed
HAS_BRIDGE=false
HAS_SIDECAR=false

if systemctl is-enabled bridge.service &>/dev/null; then
  HAS_BRIDGE=true
fi

if systemctl is-enabled webbridge.service &>/dev/null; then
  HAS_SIDECAR=true
fi

if [ "$HAS_BRIDGE" = false ]; then
  echo "Error: No DVI bridge installation detected."
  echo "Please run install.sh first."
  exit 1
fi

echo "== Current installation =="
echo "Bridge: $HAS_BRIDGE"
echo "Sidecar: $HAS_SIDECAR"
echo "Current version: $CURRENT_VERSION"
echo ""

echo "== Checking latest release =="
LATEST=$(curl -s https://api.github.com/repos/$REPO/releases/latest | grep tag_name | cut -d '"' -f 4)

echo "Latest version: $LATEST"

if [ "$CURRENT_VERSION" = "$LATEST" ]; then
  echo "Already up to date"
  exit 0
fi

echo ""
echo "== Updating to $LATEST =="
RELEASE_DIR="$BASE/releases/$LATEST"
mkdir -p "$RELEASE_DIR"
cd /tmp

PROFILE=$(cat "$BASE/current/PROFILE" 2>/dev/null || true)
if [ -z "$PROFILE" ]; then
  # Older sidecar installations also used MQTT; preserve both integrations.
  if [ "$HAS_SIDECAR" = true ]; then PROFILE=combined; else PROFILE=ha; fi
fi
case "$PROFILE" in
  ha) TARBALL="dvi-bridge-basic-$LATEST.rpi.tar.gz" ;;
  sidecar) TARBALL="dvi-sidecar-$LATEST.rpi.tar.gz" ;;
  combined) TARBALL="dvi-complete-runtime-$LATEST.rpi.tar.gz" ;;
  *) echo "Error: Unknown installed profile '$PROFILE'"; exit 1 ;;
esac
echo "Downloading $PROFILE update..."
URL="https://raw.githubusercontent.com/$REPO/main/bridge_assets/$LATEST/$TARBALL"
wget -q "$URL" -O "$TARBALL"
tar xzf "$TARBALL" -C "$RELEASE_DIR" --strip-components=1

echo ""
echo "== Updating Python dependencies =="
source "$BASE/venv/bin/activate"
pip install --upgrade pip -q

# Install dependencies from available requirements.txt
if [ -f "$RELEASE_DIR/requirements.txt" ]; then
  pip install -r "$RELEASE_DIR/requirements.txt" -q
elif [ -f "$RELEASE_DIR/sidecar/requirements.txt" ]; then
  pip install -r "$RELEASE_DIR/sidecar/requirements.txt" -q
fi

echo "== Preparing persistent sensor history =="
if [ "$PROFILE" != ha ] && ! grep -Eq '^[[:space:]]*(export[[:space:]]+)?DVI_HISTORY_DIR[[:space:]]*=' "$BASE/.env"; then
  printf '\nDVI_HISTORY_DIR=%s/history\n' "$BASE" >> "$BASE/.env"
fi

# Stop before switching releases so pending SQLite samples are committed.
sudo systemctl stop bridge.service
if [ "$PROFILE" != ha ] && [ -f "$BASE/current/sensor_history.json" ] && [ ! -f "$RELEASE_DIR/sensor_history.json" ]; then
  sudo cp -p "$BASE/current/sensor_history.json" "$RELEASE_DIR/sensor_history.json"
fi

echo "== Updating current symlink =="
ln -sfn "$RELEASE_DIR" "$BASE/current"

echo ""
echo "== Restarting services =="
if [ "$HAS_BRIDGE" = true ]; then
  sudo systemctl restart bridge.service
  echo "✓ Bridge service restarted"
fi

if [ "$HAS_SIDECAR" = true ]; then
  for unit in dvi-tunnel.service device-channel.service dvi-tunnels-ready.service \
      dvi-heartbeat.service dvi-heartbeat.timer dvi-tunnel-watchdog.service dvi-tunnel-watchdog.timer; do
    sudo cp "$RELEASE_DIR/systemd/$unit" "/etc/systemd/system/$unit"
  done
  sudo systemctl daemon-reload
  if systemctl is-active --quiet device-channel; then
    sudo systemctl restart device-channel
  fi
  sudo systemctl restart webbridge.service
  echo "✓ Sidecar service restarted"
fi

echo ""
echo "== Update complete =="
echo "Updated from $CURRENT_VERSION to $LATEST"
