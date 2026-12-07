# SO101-Studio — Dual-Arm Robot Studio & MuJoCo RL Suite

> **Created & Maintained by [Ronie Joseph](https://github.com/roniejosephv-star)** (`roniejosephv@gmail.com`) • **Armature AI Labs**  
> **Repository**: [`https://github.com/armature-ai-labs/SO101-Studio`](https://github.com/armature-ai-labs/SO101-Studio) • **License**: [Apache 2.0](LICENSE)

A professional web application and physics simulation environment designed for the **ThinkRobotics SO-ARM101 / SO-100 (Hugging Face LeRobot)** dual-arm robotic system.

Supports **Leader-Follower (Bilateral Kinesthetic Teaching)**, **Initial Range & Zero Calibration**, **Direct Servo Control (Feetech STS3215 @ 1M baud)**, **Cartesian Coordinate Control (IK/FK)**, **Action Group Sequencing**, and **Real-Time MuJoCo 4.0.1 Physics Simulation Training**.

---

## 🚀 Quickstart

```bash
git clone https://github.com/armature-ai-labs/SO101-Studio.git
cd SO101-Studio
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
cp config/calibration.example.json config/calibration.json
python server.py
```

Open **[http://localhost:8080](http://localhost:8080/)** in your browser.

---

## 📸 Overview & Features

Inspired by the NexARM Host PC software architecture shown in your screenshot:

| Mode | Capability |
| :--- | :--- |
| **🎮 Joint & Servo Control** | Real-time direct control over Servos 1 to 6 (Shoulder Pan, Shoulder Lift, Elbow, Wrist Pitch, Wrist Roll, Gripper). Monitor raw ticks (0..4095), angular degrees, speed, acceleration, and torque toggles. |
| **🔄 Leader-Follower Teleoperation** | Bilateral mirroring: Move the **Leader Arm** freely by hand (torque uncoupled/free-lead) while the **Follower Arm** tracks every gesture stiffly in real time (< 5ms latency). |
| **📐 Coordinate Control (IK / FK)** | Cartesian jogging in X, Y, Z space with selectable step sizes (5mm, 10mm, 25mm), end-effector pose readouts, and gripper opening controls. |
| **🎬 Action Group & Trajectory Planner** | Record waypoints step-by-step or capture full kinesthetic teaching trajectories. Export directly to **Hugging Face LeRobot Dataset** format (.json). |
| **🤖 MuJoCo 4.0.1 Training Session** | High-fidelity MuJoCo MJCF physics model with table, target objects, and cameras. Run automated reinforcement learning / reaching policies, track live reward progression, target distance, and success rates. |
| **⚡ Diagnostics & Bus Servo Tuning** | Feetech STS3215 bus voltage, operating temperature, PID parameters, and zero-calibration adjustments. |

---

## 🛠️ System Architecture

```
Arm Mujoco training/
├── mujoco_env/
│   ├── models/
│   │   └── so101/               # TheRobotStudio's SO-101 MJCF (so101_new_calib.xml), meshes, Apache-2.0
│   ├── so100_env.py             # Gymnasium/MuJoCo simulation environment
│   └── train_session.py         # Policy gradient reaching & training engine
├── hardware/
│   ├── feetech_protocol.py      # Feetech STS3215 1Mbps UART packet protocol
│   └── arm_controller.py        # Bilateral Leader-Follower manager & safety clamp
├── static/
│   ├── index.html               # NexARM Dark UI single-page application
│   ├── css/style.css            # Dark cyber-industrial styling
│   └── js/
│       ├── app.js               # Application coordinator & state sync
│       ├── robot_3d.js          # Three.js 3D Digital Twin (Follower + Ghost Leader)
│       └── web_serial.js        # Direct in-browser Web Serial API connector
├── server.py                    # High-performance async web & WebSocket server
├── start.sh                     # One-click startup script
└── .venv/                       # Python 3.11 virtual environment (MuJoCo, NumPy, PySerial)
```

---

## 🚀 Quick Start Guide

### 1. Launch the Application

In your terminal, simply execute:
```bash
./start.sh
```
Or directly via the Python environment:
```bash
.venv/bin/python server.py
```

Open your browser to:
**`http://localhost:8080`**

*(Google Chrome, Microsoft Edge, or Chromium-based browsers are recommended for direct Web Serial API hardware support).*

---

### 2. Connecting Your Hardware Arms

You can connect both arms using either **Direct Web Serial (in-browser)** or the **System Serial Port**:

1. **Leader Arm (Teacher/Passive)**:
   - Connect the USB adapter for the Leader arm.
   - In the top toolbar under **Leader Arm**, click **Web Serial** (to pair directly via browser) or select the serial port from the dropdown (e.g. `/dev/cu.usbserial-110` or `/dev/ttyACM1`) and click **Connect**.
   - The Leader arm will automatically release torque so you can move it freely by hand.

2. **Follower Arm (Active/Actuated)**:
   - Connect the USB adapter for the Follower arm.
   - Under **Follower Arm**, select its port (or click **Web Serial**) and click **Connect**.
   - The Follower arm will engage stiff holding torque to accurately execute movements.

3. **Virtual / Simulator Mode**:
   - If hardware is not plugged in, the system defaults to **Virtual Simulator (Mock)** mode, allowing you to test all kinematics, 3D digital twins, and MuJoCo simulation immediately!

---

### 3. Running Leader-Follower Teleoperation

1. Switch to the **Leader-Follower** tab.
2. Click **⚡ Enable Mirror (Leader ➔ Follower)**.
3. Physically move the Leader arm: the 3D twin shows both the ghost leader arm and solid follower arm syncing in real time.
4. Click **⏺ Record Trajectory** while performing a manipulation task.
5. Click **💾 Export Hugging Face LeRobot Dataset** to save the recorded motion sequence.

---

### 4. Running a Training Session in MuJoCo

1. Switch to the **MuJoCo Training** tab.
2. Click **▶ Start Training Session**.
3. Watch the simulated SO-100 arm iteratively train on goal-directed reaching and grasping.
4. The live HUD displays:
   - **Episode count** and **Success Rate (%)**
   - **Episode Reward chart** plotted in real time
   - **Distance to Target (m)** as the end-effector converges
5. You can also teleoperate the MuJoCo simulated robot arm using your physical Leader arm or the UI sliders!
