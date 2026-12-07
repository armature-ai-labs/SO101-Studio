#!/usr/bin/env bash
# The calibrator on :8090 under LeRobot's venv. CALIBRATOR_FAKE=1 ./calibrator/start.sh for pretend arms.
set -e
cd "$(dirname "$0")/.."
exec "${LEROBOT_PYTHON:-$HOME/Personal/brewric-research/lab/lerobot-venv/bin/python}" -m calibrator.server
