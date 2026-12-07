#!/usr/bin/env bash
# Startup script for NexARM / SO-100 Robot Studio & MuJoCo Teleoperation
set -e

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
cd "$DIR"

echo "=========================================================="
echo "  NexARM / SO-100 Studio - Dual Arm Controller & MuJoCo   "
echo "  Hugging Face LeRobot & Teleoperation Platform           "
echo "=========================================================="

PORT=8080
echo "[+] Starting server at http://localhost:${PORT}"
echo "[+] Open http://localhost:${PORT} in your web browser (Chrome/Edge recommended for direct Web Serial)"

exec .venv/bin/python server.py
