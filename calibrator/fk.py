"""Client for fk_worker.py: one long-lived subprocess under Studio's Python, one request at a time."""

import asyncio
import json
import logging
import os
from pathlib import Path

log = logging.getLogger("calibrator.fk")

STUDIO_DIR = Path(__file__).resolve().parent.parent
STUDIO_PYTHON = os.environ.get("STUDIO_PYTHON", str(STUDIO_DIR / ".venv" / "bin" / "python"))
WORKER = Path(__file__).resolve().parent / "fk_worker.py"


class Kinematics:
    def __init__(self):
        self.process = None
        self.lock = asyncio.Lock()

    async def start(self):
        if not Path(STUDIO_PYTHON).exists():
            log.warning("No Studio Python at %s: the 3D view stays empty (set STUDIO_PYTHON)", STUDIO_PYTHON)
            return
        self.process = await asyncio.create_subprocess_exec(
            STUDIO_PYTHON, str(WORKER), cwd=str(STUDIO_DIR),
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
        )
        log.info("Kinematics worker started (pid %s)", self.process.pid)

    async def transforms(self, ticks_by_id):
        """{body: {pos, mat}} for robot_3d.js applyTransformsToArm, or None without the worker."""
        if self.process is None or self.process.returncode is not None:
            return None
        async with self.lock:
            self.process.stdin.write((json.dumps(ticks_by_id) + "\n").encode())
            await self.process.stdin.drain()
            line = await self.process.stdout.readline()
        return json.loads(line) if line else None

    async def stop(self):
        if self.process is None or self.process.returncode is not None:
            return
        self.process.stdin.close()
        await self.process.wait()
