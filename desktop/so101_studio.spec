# PyInstaller recipe for the desktop app. From the repository root:
#   pip install -r requirements.txt -r desktop/requirements.txt pyinstaller
#   pyinstaller desktop/so101_studio.spec --noconfirm
# Output: dist/SO101 Studio/ (Windows, Linux) or dist/SO101 Studio.app (macOS).
# On macOS set LIBUSB_DYLIB to libusb-1.0's dylib (brew install libusb) so the CAN adapter works.
import os
import sys

from PyInstaller.utils.hooks import collect_all, collect_submodules

ROOT = os.path.abspath(os.path.join(SPECPATH, ".."))
sys.path.insert(0, ROOT)
from desktop import APP_ID, APP_NAME, __version__  # noqa: E402

datas = [
    (os.path.join(ROOT, "static"), "static"),
    (os.path.join(ROOT, "mujoco_env", "models"), os.path.join("mujoco_env", "models")),
    (os.path.join(ROOT, "config", "calibration.example.json"), "config"),
    (os.path.join(ROOT, "desktop", "icons", "icon-512.png"), os.path.join("desktop", "icons")),
]
binaries = []
hiddenimports = (
    ["server", "desktop.app", "desktop.routes", "desktop.hardware", "desktop.settings"]
    + collect_submodules("hardware") + collect_submodules("mujoco_env") + collect_submodules("calibrator")
    + collect_submodules("wakepy")                      # picks its keep-awake method at run time
    + collect_submodules("can.interfaces")              # python-can loads interfaces by name
    + ["gs_usb", "usb", "usb.backend.libusb1"]
)
for package in ("mujoco", "piper_sdk"):
    d, b, h = collect_all(package)
    datas, binaries, hiddenimports = datas + d, binaries + b, hiddenimports + h

libusb = os.environ.get("LIBUSB_DYLIB")
if sys.platform == "darwin" and libusb and os.path.exists(libusb):
    binaries.append((libusb, "."))
    # piper_can looks for this exact name inside the bundle
    if os.path.basename(libusb) != "libusb-1.0.dylib":
        import shutil, tempfile
        tmp = os.path.join(tempfile.mkdtemp(), "libusb-1.0.dylib")
        shutil.copy(libusb, tmp)
        binaries.append((tmp, "."))

icon = {"darwin": "icon.icns", "win32": "icon.ico"}.get(sys.platform, "icon-512.png")
icon = os.path.join(ROOT, "desktop", "icons", icon)

a = Analysis(
    [os.path.join(ROOT, "desktop", "__main__.py")],
    pathex=[ROOT],
    binaries=binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    excludes=["tkinter", "matplotlib", "pytest", "playwright", "IPython"],
    noarchive=False,
)
pyz = PYZ(a.pure)
exe = EXE(
    pyz, a.scripts, [],
    exclude_binaries=True,
    name=APP_NAME,
    console=False,
    icon=icon,
    version=None,
)
coll = COLLECT(exe, a.binaries, a.datas, name=APP_NAME)

if sys.platform == "darwin":
    app = BUNDLE(
        coll,
        name=f"{APP_NAME}.app",
        icon=icon,
        bundle_identifier=APP_ID,
        version=__version__,
        info_plist={
            "CFBundleDisplayName": APP_NAME,
            "CFBundleShortVersionString": __version__,
            "NSHighResolutionCapable": True,
            "LSMinimumSystemVersion": "11.0",
            "NSHumanReadableCopyright": "Armature AI Labs",
        },
    )
