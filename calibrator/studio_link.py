"""
Asks SO101-Studio (server.py on :8080) to let go of an arm's serial port before calibrating, and to take it back
after. Studio accepts arm commands only from a loopback peer with a local Origin (its local_origin_only middleware).
"""

import logging
import os
import subprocess
from dataclasses import dataclass

import aiohttp

from arm_assignment import same_device

log = logging.getLogger("calibrator.studio")

STUDIO_URL = os.environ.get("STUDIO_URL", "http://127.0.0.1:8080")
STUDIO_ORIGIN = "http://localhost:8080"
STUDIO_TIMEOUT_S = 5
LSOF_TIMEOUT_S = 3


@dataclass
class StudioReply:
    reached: bool       # False when Studio isn't running
    success: bool
    message: str


class StudioLink:
    async def _post(self, path, body):
        try:
            async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=STUDIO_TIMEOUT_S)) as http:
                async with http.post(f"{STUDIO_URL}{path}", json=body, headers={"Origin": STUDIO_ORIGIN}) as resp:
                    reply = await resp.json(content_type=None)
        except aiohttp.ClientConnectorError:
            return StudioReply(False, True, f"Studio isn't running at {STUDIO_URL}: nothing to release.")
        except (aiohttp.ClientError, TimeoutError, ValueError) as e:
            return StudioReply(True, False, f"Studio didn't answer {path}: {e}")
        message = reply.get("message") or ("Done." if reply.get("success") else "Studio refused.")
        log.info("Studio %s %s -> %s", path, body, reply)
        return StudioReply(True, bool(reply.get("success")), message)

    async def release(self, arm):
        """Studio closes the port; its disconnect turns that arm's torque off and stops the pair's mirroring."""
        return await self._post("/api/disconnect", {"pair": arm.pair, "arm": arm.kind})

    async def reconnect(self, arm):
        return await self._post("/api/connect", {"pair": arm.pair, "arm": arm.kind, "port": arm.port})


class FakeStudioLink:
    """CALIBRATOR_FAKE=1: Studio is never contacted; it answers as if it released and took back the arm."""

    async def release(self, arm):
        return StudioReply(True, True, "Fake mode: Studio was not contacted.")

    async def reconnect(self, arm):
        return StudioReply(True, True, "Fake mode: Studio was not contacted.")


def port_holders(port):
    """Other processes holding the board open, as 'name (pid N)'. macOS opens serial ports non-exclusively, so two
    programs could otherwise talk over each other on one bus. Both /dev/cu.X and /dev/tty.X are checked."""
    name = os.path.basename(port)
    candidates = {f"/dev/{name}", f"/dev/{name.replace('cu.', 'tty.', 1)}"}
    devices = [path for path in candidates if os.path.exists(path) and same_device(path, port)]
    if not devices:
        return []
    result = subprocess.run(["lsof", "-F", "pc", *devices], capture_output=True, text=True, timeout=LSOF_TIMEOUT_S)
    holders, pid = [], None
    for line in result.stdout.splitlines():
        if line.startswith("p"):
            pid = int(line[1:])
        elif line.startswith("c") and pid != os.getpid():
            holders.append(f"{line[1:]} (pid {pid})")
    return holders
