"""Cross-platform CAN transport helpers for AgileX Piper (macOS gs_usb & Linux socketcan)."""

import ctypes
import glob
import logging
import os
import platform
import sys
import time

log = logging.getLogger("so101.piper_can")

_CANDLELIGHT_IDS = ((0x1D50, 0x606F), (0x1209, 0x2323), (0x16D0, 0x10B8))
_MACOS_LIBUSB_PATHS = (
    "/opt/homebrew/lib/libusb-1.0.dylib",
    "/usr/local/lib/libusb-1.0.dylib",
)
_PATCHED = False


def _find_macos_libusb():
    if getattr(sys, "frozen", False):   # the desktop app bundles libusb next to its other libraries
        bundled = os.path.join(getattr(sys, "_MEIPASS", ""), "libusb-1.0.dylib")
        if os.path.exists(bundled):
            return bundled
    for path in _MACOS_LIBUSB_PATHS:
        if os.path.exists(path):
            return path
    return None


def _ensure_macos_libusb():
    if platform.system().lower() != "darwin":
        return None
    lib_path = _find_macos_libusb()
    if lib_path:
        lib_dir = os.path.dirname(lib_path)
        cur = os.environ.get("DYLD_LIBRARY_PATH", "")
        if lib_dir not in cur.split(":"):
            os.environ["DYLD_LIBRARY_PATH"] = f"{lib_dir}:{cur}" if cur else lib_dir
        ctypes.CDLL(lib_path)
    return lib_path


def piper_sdk_available():
    """Return (True, None) when optional Piper CAN dependencies are importable."""
    try:
        _ensure_macos_libusb()
        import can  # noqa: F401
        import piper_sdk  # noqa: F401
        if platform.system().lower() == "darwin":
            import gs_usb  # noqa: F401
            import usb.core  # noqa: F401
        return True, None
    except Exception as exc:
        return False, str(exc)


def _scan_gs_usb_devices():
    """Return discovered gs_usb adapters as [(bus, address, product, serial), ...]."""
    try:
        lib_path = _ensure_macos_libusb()
        import usb.backend.libusb1
        import usb.core

        backend = (
            usb.backend.libusb1.get_backend(find_library=lambda _: lib_path)
            if lib_path
            else usb.backend.libusb1.get_backend()
        )
        if backend is None:
            return []
        found = []
        for vid, pid in _CANDLELIGHT_IDS:
            for dev in usb.core.find(find_all=True, idVendor=vid, idProduct=pid, backend=backend) or ():
                product = getattr(dev, "product", None) or "candleLight USB-CAN"
                serial = getattr(dev, "serial_number", None) or f"{dev.bus}:{dev.address}"
                found.append((dev.bus, dev.address, product, serial))
        return found
    except Exception as exc:
        log.debug("gs_usb scan unavailable: %s", exc)
        return []


def list_can_ports():
    """Return available CAN adapters for AgileX Piper without opening them."""
    ports = []
    if platform.system().lower() == "linux":
        for path in sorted(glob.glob("/sys/class/net/can*")):
            iface = os.path.basename(path)
            ports.append({"device": iface, "description": f"SocketCAN ({iface})"})
    for idx, (bus, addr, product, serial) in enumerate(_scan_gs_usb_devices()):
        ports.append({
            "device": f"gs_usb:{bus}:{addr}",
            "description": f"{product} (…{str(serial)[-6:]})",
            "index": idx,
        })
    return ports


def _apply_gs_usb_patches():
    """Patch gs_usb and piper_sdk C_STD_CAN once so gs_usb works cleanly on macOS."""
    global _PATCHED
    if _PATCHED:
        return

    lib_path = _ensure_macos_libusb()
    import can
    import gs_usb
    import usb.backend.libusb1
    import usb.core
    from piper_sdk.hardware_port.can_encapsulation_v0_4_0 import C_STD_CAN

    if platform.system().lower() == "darwin":
        orig_start = gs_usb.GsUsb.start

        @classmethod
        def _macos_scan(cls):
            backend = (
                usb.backend.libusb1.get_backend(find_library=lambda _: lib_path)
                if lib_path
                else usb.backend.libusb1.get_backend()
            )
            devs = []
            for vid, pid in _CANDLELIGHT_IDS:
                for dev in usb.core.find(find_all=True, idVendor=vid, idProduct=pid, backend=backend) or ():
                    dev.is_kernel_driver_active = lambda _intf: False
                    devs.append(cls(dev))
            return devs

        def _macos_start(self, *args, **kwargs):
            self.gs_usb.is_kernel_driver_active = lambda _intf: False
            return orig_start(self, *args, **kwargs)

        gs_usb.GsUsb.scan = _macos_scan
        gs_usb.GsUsb.start = _macos_start

    orig_init = C_STD_CAN.Init
    orig_create_bus = C_STD_CAN._create_bus
    orig_is_ok = C_STD_CAN.is_can_bus_ok

    def _patched_init(self):
        if str(self.bustype) == "gs_usb":
            self._share_bus_between_rx_tx = True
        return orig_init(self)

    def _parse_gs_usb_target(channel_name):
        parts = str(channel_name).split(":")
        if len(parts) == 3 and parts[1].isdigit() and parts[2].isdigit():
            return int(parts[1]), int(parts[2])
        return None, None

    def _patched_create_bus(self):
        if str(self.bustype) == "gs_usb":
            devs = gs_usb.GsUsb.scan()
            if not devs:
                raise ConnectionError("No candleLight / gs_usb CAN adapter found.")
            target_bus, target_addr = _parse_gs_usb_target(self.channel_name)
            chosen = devs[0].gs_usb
            if target_bus is not None:
                for cand in devs:
                    if cand.gs_usb.bus == target_bus and cand.gs_usb.address == target_addr:
                        chosen = cand.gs_usb
                        break
            return can.interface.Bus(
                interface="gs_usb",
                channel=chosen.product or 0,
                bus=chosen.bus,
                address=chosen.address,
                bitrate=self.expected_bitrate,
            )
        return orig_create_bus(self)

    def _patched_is_ok(self, bus=None):
        if str(self.bustype) == "gs_usb":
            return self.CAN_STATUS.BUS_STATE_ACTIVE if bus is not None else self.CAN_STATUS.BUS_STATE_UNKNOWN
        return orig_is_ok(self, bus=bus)

    C_STD_CAN.Init = _patched_init
    C_STD_CAN._create_bus = _patched_create_bus
    C_STD_CAN.is_can_bus_ok = _patched_is_ok
    _PATCHED = True


def connect_piper_bus(channel: str = "gs_usb:0", bitrate: int = 1000000, piper_init: bool = False):
    """Open C_PiperInterface_V2 over gs_usb (macOS/USB) or socketcan (Linux)."""
    ok, err = piper_sdk_available()
    if not ok:
        raise RuntimeError(f"Piper CAN dependencies missing ({err}). Install with: pip install -e '.[piper]'")

    from piper_sdk import C_PiperInterface_V2

    if str(channel).startswith("gs_usb"):
        _apply_gs_usb_patches()
        piper = C_PiperInterface_V2(can_name=channel, judge_flag=False, can_auto_init=False)
        piper.CreateCanBus(can_name=channel, bustype="gs_usb", expected_bitrate=bitrate, judge_flag=False)
        piper.ConnectPort(can_init=False, piper_init=piper_init, start_thread=True)
    else:
        piper = C_PiperInterface_V2(can_name=channel, judge_flag=True, can_auto_init=True)
        piper.ConnectPort(can_init=False, piper_init=piper_init, start_thread=True)
    time.sleep(0.4)
    return piper
