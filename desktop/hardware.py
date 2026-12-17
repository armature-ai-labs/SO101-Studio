"""
The start window's hardware check: what each setup needs, what is plugged in, and what can be fixed from here.

Nothing here opens a port or moves anything: it lists devices, reads files and checks permissions.
Status: "ok"; "todo" (Studio opens, something is left to do inside it); "missing" (not plugged in);
"fix" (the fix-it screen can sort it out, with a command and a button).
"""

import glob
import importlib.util
import os
import platform
import shutil
import subprocess

import serial.tools.list_ports

CAN_BITRATE = 1_000_000
IFF_UP = 0x1


def usb_serial_ports():
    """USB serial adapters (the arms' boards), whatever the OS calls them."""
    return [p for p in serial.tools.list_ports.comports() if p.vid is not None]


def _short(device):
    return device if len(device) <= 26 else device[:15] + "…" + device[-8:]


def _check(cid, label, status, detail, fix=None):
    return {"id": cid, "label": label, "status": status, "detail": detail, "fix": fix}


def socketcan_interfaces():
    """{name: is_up} for Linux SocketCAN interfaces."""
    found = {}
    for path in sorted(glob.glob("/sys/class/net/*/type")):
        try:
            if open(path).read().strip() != "280":
                continue
            iface = os.path.basename(os.path.dirname(path))
            flags = int(open(f"/sys/class/net/{iface}/flags").read().strip(), 16)
            found[iface] = bool(flags & IFF_UP)
        except (OSError, ValueError):
            continue
    return found


def can_up_command(iface):
    return f"sudo ip link set {iface} up type can bitrate {CAN_BITRATE}"


def serial_permission_check(ports):
    """Linux: the user needs read/write on the boards (the dialout group on most distributions)."""
    if platform.system() != "Linux" or not ports:
        return None
    blocked = [p.device for p in ports if not os.access(p.device, os.R_OK | os.W_OK)]
    if not blocked:
        return _check("serial_permission", "Serial port permission", "ok", "This user can open the boards.")
    return _check("serial_permission", "Serial port permission", "fix",
                  f"This user can't open {_short(blocked[0])}.",
                  {"kind": "command", "command": "sudo usermod -aG dialout $USER",
                   "after": "Log out and back in (or restart) for it to take effect."})


def _so101(config_dir, ports):
    checks = []
    n = len(ports)
    if n >= 2:
        checks.append(_check("boards", "Arm boards", "ok", f"{n} USB serial boards"))
    elif n == 1:
        checks.append(_check("boards", "Arm boards", "todo", f"1 board ({_short(ports[0].device)}): a pair needs two"))
    else:
        checks.append(_check("boards", "Arm boards", "missing", "No USB serial boards found"))
    assigned = os.path.exists(os.path.join(config_dir, "arm_assignment.json"))
    checks.append(_check("assignment", "Arm assignment", "ok" if assigned else "todo",
                         "Saved" if assigned else "Assign arms in Studio's Leader-Follower tab"))
    calibrated = os.path.exists(os.path.join(config_dir, "calibration.json"))
    checks.append(_check("calibration", "Calibration", "ok" if calibrated else "todo",
                         "Saved" if calibrated else "Not saved yet"))
    return checks


def _piper(config_dir, ports):
    from hardware.piper_can import list_can_ports, piper_sdk_available

    checks = []
    checks.append(_check("leader", "7-DOF leader", "ok" if ports else "missing",
                         _short(ports[0].device) if ports else "No USB serial board found"))

    ifaces = socketcan_interfaces()
    down = [name for name, up in ifaces.items() if not up]
    adapters = list_can_ports()
    if down:
        iface = down[0]
        checks.append(_check("can", "Piper CAN link", "fix", f"{iface} found but switched off",
                             {"kind": "can_up", "iface": iface, "command": can_up_command(iface),
                              "after": "Needed once per boot."}))
    elif adapters:
        checks.append(_check("can", "Piper CAN adapter", "ok", adapters[0]["description"]))
    else:
        checks.append(_check("can", "Piper CAN adapter", "missing", "No CAN adapter found"))

    sdk_ok, err = piper_sdk_available()
    checks.append(_check("sdk", "Piper SDK", "ok" if sdk_ok else "fix",
                         "piper_sdk ready" if sdk_ok else "Not installed",
                         None if sdk_ok else {"kind": "command", "command": "pip install -e '.[piper]'",
                                              "after": "Only when running from source: the app bundles it."}))
    calibrated = os.path.exists(os.path.join(config_dir, "piper_leader_calibration.json"))
    checks.append(_check("leader_calibration", "Leader calibration", "ok" if calibrated else "todo",
                         "Saved" if calibrated else "Not saved yet"))
    return checks


def _simulation():
    has_mujoco = importlib.util.find_spec("mujoco") is not None
    return [
        _check("mujoco", "MuJoCo", "ok" if has_mujoco else "missing", "Simulation engine ready" if has_mujoco else "Not installed"),
        _check("hardware", "Hardware", "ok", "None needed: virtual leader and follower"),
    ]


def check(profile, config_dir):
    if profile == "simulation":
        return _simulation()
    ports = usb_serial_ports()
    checks = _so101(config_dir, ports) if profile == "so101" else _piper(config_dir, ports)
    perm = serial_permission_check(ports)
    if perm:
        checks.append(perm)
    return checks


def bring_can_up(iface):
    """Linux only: asks for an administrator password through polkit (pkexec), then brings iface up."""
    if platform.system() != "Linux":
        return False, "Only needed on Linux."
    if iface not in socketcan_interfaces():
        return False, f"{iface} is not a CAN interface on this computer."
    pkexec, ip = shutil.which("pkexec"), shutil.which("ip") or "/usr/sbin/ip"
    if not pkexec:
        return False, f"This system has no password prompt Studio can use. Run it in a terminal: {can_up_command(iface)}"
    result = subprocess.run([pkexec, ip, "link", "set", iface, "up", "type", "can", "bitrate", str(CAN_BITRATE)],
                            capture_output=True, text=True, timeout=120)
    if result.returncode == 0 and socketcan_interfaces().get(iface):
        return True, f"{iface} is up at 1 Mbit/s."
    if result.returncode in (126, 127):
        return False, "The password prompt was cancelled."
    return False, (result.stderr.strip() or f"ip exited with {result.returncode}.")
