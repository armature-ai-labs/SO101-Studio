"""
Body transforms for the 3D twin from Studio's own MuJoCo model (SO100MujocoEnv.compute_leader_transforms, the call
server.py's broadcast_loop makes). Runs under Studio's .venv, which has mujoco; LeRobot's venv doesn't.
Protocol: one JSON object {servo id: ticks} per stdin line -> one JSON transforms object per stdout line.
"""

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mujoco_env.so100_env import SO100MujocoEnv  # noqa: E402 - needs the Studio root on sys.path


def main():
    env = SO100MujocoEnv()
    for line in sys.stdin:
        ticks = {int(sid): value for sid, value in json.loads(line).items()}
        sys.stdout.write(json.dumps(env.compute_leader_transforms(ticks)) + "\n")
        sys.stdout.flush()


if __name__ == "__main__":
    main()
