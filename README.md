# SO101-Studio

A browser studio for two pairs of SO-ARM101 arms (Feetech STS3215 servos, 1 Mbps): calibrate, drive joints, mirror a leader onto a follower, record demonstrations, plan action groups and train in MuJoCo. Every connected arm can also stream to [Brewric](https://brewric.com) as a live ROS 2 MCAP.

![Studio, light theme](docs/images/studio-overview.jpg)

Upstream: [armature-ai-labs/SO101-Studio](https://github.com/armature-ai-labs/SO101-Studio) by [Ronie Joseph](https://github.com/roniejosephv-star), Armature AI Labs. This branch is the Brewric lab's version of it. It adds two arm pairs, the SO-101 3D model, saved arm assignment, a guided calibrator, Brewric streaming, lab blocks and a light theme. License: [Apache 2.0](LICENSE).

## Quick start

```bash
git clone -b so101-studio https://github.com/Brewric/robot-lab.git SO101-Studio
cd SO101-Studio
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
cp config/calibration.example.json config/calibration.json
./start.sh
```

Open http://localhost:8080. Without arms plugged in, the page runs on a simulated arm, so you can try every control safely.

To use light mode, click the moon icon in the header, or open Settings and choose **Light**, **Dark** or **System**. The page remembers your choice.

## Safety first

- **E-STOP** (red, top right) turns torque off on every arm and blocks all movement until you clear it. If the page cannot confirm that a servo let go, it tells you to pull the 12 V lead.
- **Connect never moves an arm.** Motors turn on only when you press a control that moves something.
- Any control that makes an arm go limp asks you first, because the arm will drop under gravity. Hold it, then press OK.
- **Only this computer controls the arms.** The server listens on `127.0.0.1`. If you set `SO101_HOST=0.0.0.0` to open it on the LAN, other computers can watch but cannot send commands.
- To see what a control does and what it risks, hover over it (Settings > Explain on hover, on by default).

## How to use the page

### 1. Assign the boards (once per computer)

![Settings](docs/images/studio-settings.jpg)

Open **Settings** (gear icon, top right). In **Arm assignment**, pick which USB board is each arm: left leader, left follower, right leader and right follower.

- If you don't know which board is which, press **Identify** and move one arm by hand for 8 seconds. Studio shows which board moved. It only reads the boards; no motor turns on.
- Press **Save**. The assignment goes into `config/arm_assignment.json`, so every browser and every restart agrees on it.
- **Connect all** connects every saved board that is plugged in.

A red `missing` chip means that the saved board is not plugged in. When you open a row on a board that is saved as a different arm, Studio asks before it connects.

### 2. Connect a pair

The connection bar has one row per pair. The right pair shows first. Press **Add arm pair** to show the left pair.

- In each row, pick a port in the leader and follower dropdowns (**Rescan** reads the USB list again), then press **Connect**. The dot turns green when the arm answers.
- **Tabs control: Left | Right** (top of the side panel) picks the pair that the tabs act on. Sliders, mirroring, recording and tuning all go to that pair.

### 3. Calibrate (Calibration & Range)

1. Put the arm in the upright calibration pose and press **Set Mechanical Zero**.
2. Press **Start Range Sweep**, move each joint by hand to both of its limits, then press **Stop & Commit Limits**.
3. Press **Save & Commit All Calibration to EEPROM**.

**Follower (Ink)** and **Leader (Amber)** select the arm that the live display shows.

For LeRobot's calibration file, use the guided [calibrator](#calibrator) instead.

### 4. Move joints by hand (Joint Control)

![Joint control](docs/images/studio-joint-control.jpg)

Each joint has a slider, `-5 -1 +1 +5` step buttons, its range and a torque toggle. The real follower moves as you drag. Each step starts from the last target, so presses add up and do not jump. **Torque ON** and **Torque FREE** at the top apply to the whole arm.

### 5. Mirror and record (Leader-Follower)

![Leader-follower](docs/images/studio-leader-follower.jpg)

The chips beside **Enable Mirror** are the pre-flight checks. Mirroring starts only when all of them are green:

| Chip | Green means |
| :--- | :--- |
| `Ldr` | The leader answers on all six joints. |
| `Flw` | The follower answers on all six joints and has no servo error (error 32 = overload). |
| `J1`–`J6` | The leader and the follower are within 18° on that joint, so the follower will not jump. |
| `Stop` | Shows only while the E-STOP is latched or a range sweep is running. |

If a joint chip is red, press **Align**. You get a live list of how to move the leader to match the follower, with the worst joint first, and arrows on the leader in the 3D view. Nothing moves when you use Align.

Then press **Start Live Teleoperation** (or **Enable Mirror** in the bar). The follower eases onto the leader and then copies it. The panel shows the loop latency and the torque state of each arm.

**Record Demonstration** captures the motion. **Export Hugging Face LeRobot Dataset** saves it as `.json`.

### 6. Other tabs

| Tab | What you do there |
| :--- | :--- |
| **Coordinate (IK)** | Jog the end effector in X, Y and Z in 5, 10 or 25 mm steps, or send a target coordinate. |
| **Action Group** | Add the current pose as a step, then use **Run Sequence**, **Stop** or **Clear**. Save and load sequences as JSON. |
| **MuJoCo Training** | Pick a benchmark task, then **Start Training**. You see the episode, success rate, tracking error and the reward curve. |
| **Servo Tuning & PID** | Read and write PID gains, overload protection and the zero offset to the servo EEPROM. |

![Coordinate (IK)](docs/images/studio-coordinate-ik.jpg)
![Action group](docs/images/studio-action-group.jpg)
![MuJoCo training](docs/images/studio-mujoco.jpg)
![Servo tuning](docs/images/studio-servo-tuning.jpg)

### 7. 3D view and cameras

- **3D view.** It shows the selected pair's follower (solid) and its leader (ghost). **Perspective**, **Front**, **Top** and **Side** set the camera. Right-click for more options. Press `F` or the corner button for full screen, and `Esc` to leave.
- **Cameras.** Press **Enable cameras**, pick a device for the **Scene** and **Wrist** tiles, then **Start**. Double-click a tile for full screen. **Snapshot** saves a PNG on this computer. Frames leave the page only while a lab block runs.

## Calibrator

![Calibrator](docs/images/calibrator.jpg)

The calibrator is a guided, five-step web replacement for `lerobot-calibrate`. The steps are: pick the arm, safety, middle pose, range of motion, review and save. It writes the same servo registers and the same `~/.cache/huggingface/lerobot/calibration` files as LeRobot. It runs under LeRobot's venv on port 8090:

```bash
./calibrator/start.sh                    # real arms
CALIBRATOR_FAKE=1 ./calibrator/start.sh  # simulated arms, temporary folder, Studio not contacted
```

Set `LEROBOT_PYTHON` if your LeRobot venv is not at `~/Personal/brewric-research/lab/lerobot-venv`.

## Streaming to Brewric and lab blocks

```bash
BREWRIC_URL=http://localhost:7070 ./start.sh
```

With `BREWRIC_URL` set, each connected arm is written as a ROS 2 MCAP under the lab's data folder and streamed to Brewric. The 30 Hz control loop never waits on the network: if Brewric is down, the stream only falls behind. The writer comes from the lab recorder (`BREWRIC_RECORDER_DIR`).

The **lab block panel** shows only with streaming on. It runs a hand-driven block from the lab plan on the selected pair, sends the camera frames into the block's MCAP, and scores attempts with the recorder's keys:

- the block's outcome keys, shown in the panel;
- `space` restarts the clock;
- `u` undoes;
- `f` marks a fault;
- `n` marks something unscripted;
- `s` marks a sync point.

The block writes the same rows as `recorder.py`, so `review_block.py` reads Studio blocks unchanged.

## AgileX Piper + 7-DOF Leader profile

Studio includes a native **Piper + 7-DOF** hardware profile (selectable from the top-left header dropdown or **Settings > Hardware profile**) for calibrating and teleoperating an **AgileX Piper** (6-DOF + parallel gripper over `gs_usb` on macOS or `socketcan` on Linux) from a **7-DOF Feetech STS3215** leader arm (`ID 1..7`):

```bash
pip install -e ".[piper]"   # optional CAN dependencies (Virtual simulation works without them)
```

- **Piper Live Monitor & Zeroing (`Calibration & Range`):** Streams `deg` / `rad`, color-coded zero-alignment bars (`green <= ±2°`, `amber <= ±10°`), `CAN Hz`, controller mode, and fault code, with error clearing (`clear_err=0xAE`) and confirmation-guarded flash zeroing (`set_zero=0xAE`).
- **7-DOF Leader Calibration:** Captures software neutral ticks (decoding STS3215 bit-15 sign-magnitude positions across `0`), runs a live min/max range sweep, and saves to `config/piper_leader_calibration.json`.
- **Direct Control & Teleoperation:** Drives Piper joints at capped step rates or mirrors the 7-DOF leader with a 2.0 s soft-start ramp, EMA smoothing, readiness chips, and global E-STOP.

## Desktop app

SO101 Studio also comes as a desktop app for macOS (Apple silicon), Windows and Linux, so nobody has to set up Python. It is the same Studio in its own window, plus:

- **Start window.** Pick SO-ARM101 pairs, Piper + 7-DOF, or simulation. A hardware check lists the boards, the CAN adapter, the SDK and calibration before anything opens. **Open in simulation** connects virtual arms for the chosen setup.
- **Fix-it screen** for what the check finds: on Linux it can bring the Piper's CAN link up (it asks for your password) or show the exact command.
- **Esc presses E-STOP** in any Studio window (not while a dialog is open), and **Studio › E-STOP** is in the menu.
- **Settings:** skip the start window, keep the computer awake while an arm is connected, and let other computers watch (view only). Stopping mirroring when the window closes is locked on.
- Calibration, arm assignment and settings live in your user data folder, so they survive reinstalling: `~/Library/Application Support/SO101 Studio` on macOS, `%LOCALAPPDATA%\Armature AI Labs\SO101 Studio` on Windows, `~/.local/share/SO101 Studio` on Linux.

**Get it:** every pull request that touches the app builds all three on GitHub Actions (the **Desktop app** workflow's artifacts). A `v*` tag also attaches them to a draft release.

- macOS: open the `.dmg` and drag **SO101 Studio** to Applications. The app isn't signed yet, so the first time, right-click it and choose **Open**.
- Windows: run `SO101-Studio-…-Windows-Setup.exe` (no admin rights needed). SmartScreen may warn about an unsigned app: **More info › Run anyway**.
- Linux: unpack the `.tar.gz` and run `./install.sh`. It adds a menu entry; `./install.sh --uninstall` removes it.

**From source:**

```bash
.venv/bin/pip install -r requirements.txt -r desktop/requirements.txt
.venv/bin/python -m desktop                 # the app
.venv/bin/python -m desktop --serve-only    # the server alone, for a browser
.venv/bin/pyinstaller desktop/so101_studio.spec --noconfirm   # build dist/SO101 Studio
```

The icon is drawn in `desktop/icons/icon_art.py`. After changing it, run `python desktop/icons/make_icons.py`.

## Configuration

| Variable | Default | Effect |
| :--- | :--- | :--- |
| `SO101_PORT` | `8080` | Port for Studio. |
| `SO101_HOST` | `127.0.0.1` | Interface to listen on. LAN clients can only watch. |
| `SO101_CONFIG_DIR` | `config/` | Where calibration and arm assignment are saved (the desktop app uses your data folder). |
| `SO101_AUTOCONNECT` | off | Set to `1` to connect every assigned, plugged-in board at start. Connecting never moves an arm. |
| `BREWRIC_URL` | unset | Brewric server to stream to. Also turns on lab blocks. |
| `BREWRIC_RECORDER_DIR` | `~/Personal/brewric-research/lab/recorder` | Location of the lab recorder's writer and scorer. |
| `CALIBRATOR_PORT`, `CALIBRATOR_HOST` | `8090`, `0.0.0.0` | Calibrator listen address. Control is still allowed only from this computer. |
| `CALIBRATOR_FAKE` | off | Set to `1` for simulated arms. |

## Layout

```
server.py            aiohttp app: WebSocket control, pairs, E-STOP, LAN view-only
arm_assignment.py    board-to-role map (config/arm_assignment.json) and the Identify motion check
brewric_stream.py    per-arm ROS 2 MCAP writer and sender
studio_blocks.py     lab blocks: plan, scoring keys, camera frames into the MCAP
hardware/            Feetech STS3215 protocol and the leader-follower controller
calibrator/          guided LeRobot calibration on :8090
mujoco_env/          SO-101 MJCF model (TheRobotStudio, Apache-2.0), Gymnasium env, trainer
static/              the page: index.html, css/, js/ (app, robot_3d, cameras, blocks, settings, theme)
desktop/             the desktop app: native window, start window, hardware check, settings, icons, PyInstaller spec
packaging/           installers: Windows (Inno Setup), Linux (install.sh, .desktop), macOS icon
tests/               Python tests
```

## Tests

```bash
PYTHONPATH=.:.venv/lib/python3.12/site-packages uvx --python 3.12 pytest tests
```
