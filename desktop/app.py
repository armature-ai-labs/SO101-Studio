"""
The desktop app: Studio's aiohttp server on a background thread, pywebview windows in front of it.

  python -m desktop                 the app
  python -m desktop --serve-only    the server alone, no window (prints its URL)
  python -m desktop --smoke-test    start, check the start window and APIs answer, exit 0/1 (CI, frozen builds)
"""

import argparse
import asyncio
import json
import logging
import os
import socket
import sys
import threading
import time
import urllib.request

from desktop import APP_NAME, __version__
from desktop import paths

log = logging.getLogger("so101.desktop")

START_PAGE = "/desktop/start.html"
SETTINGS_PAGE = "/desktop/settings.html"
MAIN_SIZE, MIN_SIZE = (1440, 900), (1024, 680)
SETTINGS_SIZE = (900, 640)
KEEP_AWAKE_POLL_S = 2.0
SERVER_START_TIMEOUT_S = 30.0


# ------------------------------------------------------------------ one copy at a time
class SingleInstance:
    """Holds an OS file lock in the data folder: a second copy would fight the first for the serial ports."""

    def __init__(self, path):
        self.file = open(path, "a+")
        try:
            if sys.platform == "win32":
                import msvcrt
                msvcrt.locking(self.file.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(self.file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.acquired = True
        except OSError:
            self.acquired = False


# ------------------------------------------------------------------ keep the computer awake
class KeepAwake:
    """While a real arm is connected, ask the OS not to sleep: sleep cuts serial and CAN links mid-move."""

    def __init__(self, settings, server_module):
        self.settings, self.server, self.mode = settings, server_module, None
        self.stop = threading.Event()

    def real_arm_connected(self):
        s = self.server
        for mgr in s.pairs.values():
            for arm in (mgr.leader, mgr.follower):
                if arm.is_connected and not arm.is_mock:
                    return True
        return any(dev.is_connected and not dev.is_mock for dev in (s.piper_mgr.leader, s.piper_mgr.follower))

    def run(self):
        while not self.stop.wait(KEEP_AWAKE_POLL_S):
            want = self.settings.get("keep_awake") and self.real_arm_connected()
            if want and self.mode is None:
                self._enter()
            elif not want and self.mode is not None:
                self._exit()
        self._exit()

    def _enter(self):
        try:
            from wakepy import keep
            self.mode = keep.running()
            self.mode.__enter__()
            log.info("Keeping the computer awake while an arm is connected.")
        except Exception as e:   # no D-Bus on a headless Linux box, etc.: carry on without it
            log.warning("Could not keep the computer awake: %s", e)
            self.mode = None

    def _exit(self):
        if self.mode is not None:
            try:
                self.mode.__exit__(None, None, None)
            except Exception:
                pass
            self.mode = None


# ------------------------------------------------------------------ the server thread
def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def lan_address():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.0.2.1", 9))   # TEST-NET address: picks the outgoing interface, sends nothing
            return s.getsockname()[0]
    except OSError:
        return None


class StudioServer:
    def __init__(self, host, port, mount):
        self.host, self.port, self.mount = host, port, mount
        self.loop, self.runner = None, None
        self.ready, self.error = threading.Event(), None

    def start(self):
        threading.Thread(target=self._run, name="studio-server", daemon=True).start()
        if not self.ready.wait(SERVER_START_TIMEOUT_S):
            raise RuntimeError("Studio's server did not start.")
        if self.error:
            raise self.error

    def _run(self):
        import server
        from aiohttp import web

        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        try:
            self.runner = web.AppRunner(server.init_app(mount=self.mount), access_log=None)
            self.loop.run_until_complete(self.runner.setup())
            self.loop.run_until_complete(web.TCPSite(self.runner, self.host, self.port).start())
        except Exception as e:
            self.error = e
            self.ready.set()
            return
        self.ready.set()
        self.loop.run_forever()

    def stop(self):
        if self.loop and self.runner:
            try:
                asyncio.run_coroutine_threadsafe(self.runner.cleanup(), self.loop).result(10)
            except Exception:
                log.exception("Server shutdown")
            self.loop.call_soon_threadsafe(self.loop.stop)

    @property
    def base_url(self):
        return f"http://127.0.0.1:{self.port}"

    def post(self, path, body=None):
        """A POST from this computer's own page origin, as the window's pages send them."""
        req = urllib.request.Request(self.base_url + path, data=json.dumps(body or {}).encode(), method="POST",
                                     headers={"Content-Type": "application/json", "Origin": self.base_url})
        with urllib.request.urlopen(req, timeout=5) as res:
            return json.loads(res.read() or b"{}")


# ------------------------------------------------------------------ the app
class DesktopApp:
    def __init__(self, args):
        self.args = args
        self.data_dir = paths.data_dir()
        os.environ["SO101_CONFIG_DIR"] = str(paths.config_dir())   # before server.py is imported
        root = str(paths.resource_dir())
        if root not in sys.path:
            sys.path.insert(0, root)

        from desktop.settings import Settings
        self.settings = Settings(self.data_dir / "settings.json")
        self.windows = {}
        self.lan = bool(self.settings.get("allow_lan_viewers")) and not args.serve_only

    # shell interface used by desktop.routes
    def lan_url(self):
        if not self.lan:
            return None
        addr = lan_address()
        return f"http://{addr}:{self.server.port}" if addr else None

    def open_window(self, name):
        import webview
        if name == "start":
            main = self.windows.get("main")
            if main:
                main.load_url(self.server.base_url + START_PAGE)
            return
        existing = self.windows.get("settings")
        if existing is not None:
            try:
                existing.restore()
                existing.show()
                return
            except Exception:
                self.windows.pop("settings", None)
        win = webview.create_window(f"{APP_NAME} Settings", self.server.base_url + SETTINGS_PAGE,
                                    width=SETTINGS_SIZE[0], height=SETTINGS_SIZE[1], min_size=(760, 520),
                                    background_color="#111110")
        win.events.closed += lambda: self.windows.pop("settings", None)
        self.windows["settings"] = win

    def estop(self):
        try:
            self.server.post("/api/estop")
        except Exception:
            log.exception("E-STOP from the menu failed; falling back to the direct call")
            import server
            server.emergency_stop_all()

    def stop_mirroring(self):
        """Window closing or app quitting: no arm keeps following a leader nobody is watching. Followers hold."""
        import server
        for mgr in server.pairs.values():
            if mgr.is_mirroring:
                mgr.stop_teleoperation(fault="Studio closed: mirroring stopped, follower holding")
        if server.piper_mgr.is_mirroring:
            server.piper_mgr.stop_teleop(fault="Studio closed: Piper teleop stopped")

    def first_url(self):
        if self.settings.get("open_last_profile"):
            try:
                self.server.post("/api/desktop/open", {"profile": self.settings.get("last_profile"), "remember": True})
                return self.server.base_url + "/"
            except Exception:
                log.exception("Opening the remembered setup failed; showing the start window")
        return self.server.base_url + START_PAGE

    def start_server(self):
        from desktop.routes import DesktopRoutes
        routes = DesktopRoutes(self.settings, paths.config_dir(), self.data_dir, self)
        host = "0.0.0.0" if self.lan else "127.0.0.1"
        port = self.args.port if self.args.port else (self.settings.get("lan_port") if self.lan else free_port())
        self.server = StudioServer(host, port, routes.mount)
        try:
            self.server.start()
        except OSError:
            if not self.lan:
                raise
            log.warning("Port %s is busy: LAN viewing is off for this session.", port)
            self.lan = False
            self.server = StudioServer("127.0.0.1", free_port(), routes.mount)
            self.server.start()
        log.info("%s %s serving on %s", APP_NAME, __version__, self.server.base_url)

    def run(self):
        lock = SingleInstance(self.data_dir / "studio.lock")
        if not lock.acquired and not self.args.smoke_test:
            return self._already_running()
        self.start_server()

        if self.args.smoke_test:
            return self.smoke_test()
        if self.args.serve_only:
            print(self.server.base_url, flush=True)
            try:
                while True:
                    time.sleep(3600)
            except KeyboardInterrupt:
                self.stop_mirroring()
                self.server.stop()
            return 0

        import server
        import webview
        from webview.menu import Menu, MenuAction, MenuSeparator

        awake = KeepAwake(self.settings, server)
        threading.Thread(target=awake.run, name="keep-awake", daemon=True).start()

        main = webview.create_window(APP_NAME, self.first_url(), width=MAIN_SIZE[0], height=MAIN_SIZE[1],
                                     min_size=MIN_SIZE, background_color="#111110")
        main.events.closing += self.stop_mirroring
        self.windows["main"] = main
        menu = [Menu("Studio", [
            MenuAction("Start window", lambda: self.open_window("start")),
            MenuAction("Settings…", lambda: self.open_window("settings")),
            MenuSeparator(),
            MenuAction("E-STOP", self.estop),
        ])]
        icon = paths.icon_path()
        webview.start(gui="qt" if sys.platform.startswith("linux") else None, menu=menu,
                      private_mode=False, storage_path=str(self.data_dir / "webview"),
                      icon=str(icon) if icon.exists() else None,
                      debug=os.environ.get("SO101_DESKTOP_DEBUG") == "1")
        # every window is closed
        self.stop_mirroring()
        awake.stop.set()
        self.server.stop()
        return 0

    def smoke_test(self):
        ok = True
        try:
            for path in ("/api/desktop/info", START_PAGE, SETTINGS_PAGE, "/desktop/setup.html", "/",
                         "/api/desktop/hardware?profile=piper_7dof", "/api/desktop/hardware?profile=so101"):
                with urllib.request.urlopen(self.server.base_url + path, timeout=15) as res:
                    print(f"  {res.status} {path}")
                    ok &= res.status == 200
            opened = self.server.post("/api/desktop/open", {"profile": "simulation"})
            print(f"  open simulation -> {opened.get('success')}")
            ok &= bool(opened.get("success"))
        except Exception as e:
            print(f"  smoke test failed: {e}")
            ok = False
        self.stop_mirroring()
        self.server.stop()
        print("SMOKE TEST", "PASSED" if ok else "FAILED", flush=True)
        return 0 if ok else 1

    def _already_running(self):
        msg = f"{APP_NAME} is already open. Close the other window first: two copies would fight over the arms' ports."
        if self.args.serve_only:
            print(msg, file=sys.stderr)
            return 1
        import webview
        webview.create_window(APP_NAME, html=f"<body style='font-family:monospace;background:#111110;color:#f6f6f2;"
                                             f"padding:32px;line-height:1.6'>{msg}</body>", width=520, height=200)
        webview.start(gui="qt" if sys.platform.startswith("linux") else None)
        return 1


def main(argv=None):
    parser = argparse.ArgumentParser(prog="so101-studio", description=f"{APP_NAME} desktop app")
    parser.add_argument("--serve-only", action="store_true", help="run the server without a window")
    parser.add_argument("--smoke-test", action="store_true", help="start, check the pages and APIs answer, exit")
    parser.add_argument("--port", type=int, default=0, help="fixed port (default: a free one)")
    parser.add_argument("--version", action="version", version=f"{APP_NAME} {__version__}")
    args = parser.parse_args(argv)
    if args.smoke_test and not os.environ.get("SO101_DATA_DIR"):
        # A smoke test opens a setup, which saves it as the last one: keep that out of the user's real settings.
        import tempfile
        os.environ["SO101_DATA_DIR"] = tempfile.mkdtemp(prefix="so101-smoke-")
    handlers = [logging.FileHandler(paths.data_dir() / "studio.log", encoding="utf-8")]
    if sys.stdout is None:   # a windowed build on Windows has no console: print() would raise
        sys.stdout = sys.stderr = open(paths.data_dir() / "console.log", "a", encoding="utf-8", buffering=1)
    else:
        handlers.append(logging.StreamHandler())
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s", handlers=handlers)
    logging.getLogger("aiohttp.access").setLevel(logging.WARNING)
    return DesktopApp(args).run()
