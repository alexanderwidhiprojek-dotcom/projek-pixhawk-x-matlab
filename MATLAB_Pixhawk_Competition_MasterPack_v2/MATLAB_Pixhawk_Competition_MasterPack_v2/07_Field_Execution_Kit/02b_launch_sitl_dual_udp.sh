#!/usr/bin/env bash
# ==============================================================================
# MATLAB x PIXHAWK — ArduCopter SITL Dual-UDP Launcher (WSL2 / Linux)
# Menjalankan ArduCopter SITL Hari 1 dengan 2 output UDP simultan:
#   - 127.0.0.1:14550 -> QGroundControl
#   - 127.0.0.1:14551 -> MATLAB run_competition_flight('SITL')
# ==============================================================================
set -e
ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
WIN_HOST_IP="${WIN_HOST_IP:-127.0.0.1}"

if [ ! -d "$ARDUPILOT_DIR" ]; then
  echo "[ERROR] Folder ArduPilot tidak ditemukan di: $ARDUPILOT_DIR"
  echo "Set variabel lingkungan: export ARDUPILOT_DIR=/path/to/ardupilot"
  exit 1
fi

echo "[SITL] Meluncurkan ArduCopter Quad-X (Home: Malang, Indonesia)..."
echo "[SITL] Out 1 (QGC)    : udp:${WIN_HOST_IP}:14550"
echo "[SITL] Out 2 (MATLAB) : udp:${WIN_HOST_IP}:14551"

cd "$ARDUPILOT_DIR"
sim_vehicle.py -v ArduCopter -f quad \
  --custom-location=-7.9525,112.6137,460,0 \
  --out="udp:${WIN_HOST_IP}:14550" \
  --out="udp:${WIN_HOST_IP}:14551" \
  --console --map
