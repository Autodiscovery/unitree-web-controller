# Unitree Humanoid Web Controller & 3D Monitor

![Unitree Web Controller Screenshot](Unitree_dashboard.jpg)

A full-featured, offline-capable web controller and real-time 3D telemetry dashboard designed to run directly onboard Unitree humanoid robots (**G1**, **H2**, **H2-X**, **R1**, and **H1**).

> **Setting up a brand-new robot?** Follow the complete step-by-step **[New Robot Installation Guide (INSTALL.md)](INSTALL.md)**.

![Status](https://img.shields.io/badge/Status-Production-green) ![Python](https://img.shields.io/badge/Python-3.8+-blue) ![License](https://img.shields.io/badge/License-MIT-yellow)

---

## Features

- **Multi-Robot Architecture**: Profiles and controllers for **Unitree G1 (29-DOF)**, **H2**, **H2-X**, **R1**, and **H1 (19-DOF)**.
- **3D Temperature & Pose Visualizer**: Real-time URDF + STL rendering with live joint positions and color-coded motor winding/surface temperatures (30 °C → 120 °C).
- **Web Remote Control & Drive Pad**:
  - Updated for **G1 Motion Control Version > 8.6.0.0** (Mode, Motion Control Switching, Interactional gestures, Voice Mode, and full 13-routine Dance tab).
  - Live virtual Drive Pad joystick (`rt/wirelesscontroller` + HTTP fallback) and one-click Damping / E-Stop.
- **LiDAR Mapping & Waypoint Navigation**:
  - Native **Livox SDK2** driver for MID-360 with automatic IMU gravity-leveling and ground/wall segmentation.
  - Interactive 2D/3D map viewer, drop waypoints, build ordered waypoint missions, run / pause / continue / repeat missions, and real-time obstacle avoidance.
- **100% On-Robot Offline Voice Control**:
  - Runs directly on robot PC2 using **Silero VAD** + **sherpa-onnx** (no cloud or browser mic required).
  - Supports G1's built-in 4-mic array (`239.168.123.161:5555`) + `AudioClient` TTS/LED feedback, and auto-detects hot-plugged USB mics on H2 / H2-X / R1.
  - Customizable **"Record Your Own" wake word** (default: **`robot`**) plus instant wake-word-free emergency **`stop`**.
  - Built-in voice commands: *stop*, *move forward X steps*, *move back*, *turn left / right*, *start / pause / continue mission*, *place waypoint*, *go to waypoint X*, *say hello (wave)*, *get up*, *lie down* (with safety confirmation).
- **Optional VR / XR Teleoperation**: Launch and control Meta Quest 3 teleoperation directly from the dashboard.
- **Operator Help Guide**: Built-in Web UI Help modal covering safety, remote combos, G1 body & R3 LED color codes, missions, voice commands, and troubleshooting.
- **Offline Ready & Boot Service**: All frontend JS/3D assets and voice models run locally; includes a `systemd` unit for automatic launch on boot.

---

## Quick Start (Summary)

For complete instructions on a fresh robot (including Livox SDK2, G1 `vui_service` wake-up mode, USB microphones, `systemd` auto-start, and VR teleop), see **[INSTALL.md](INSTALL.md)**.

```bash
# 1. Clone repo & Unitree SDK2 Python
git clone https://github.com/Autodiscovery/unitree-web-controller.git Unitree-temperature-monitor
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git

# 2. Create venv & install dependencies
cd Unitree-temperature-monitor
python3 -m venv .venv && source .venv/bin/activate
pip install cyclonedds==0.10.2
pip install -e ../unitree_sdk2_python
pip install -r requirements.txt

# 3. Download offline voice models (Silero VAD + sherpa-onnx English ASR)
./scripts/download_voice_models.sh

# 4. Run on a real robot (g1, h2, h2x, r1, or h1)
UNITREE_ROBOT=g1 UNITREE_INTERFACE=eth0 ./run_g1.sh
```

Open **`http://<ROBOT_PC2_IP>:8081`** (default G1 PC2: `http://192.168.123.164:8081`).

### Enable Auto-Start on Boot (`systemd`)

```bash
sudo install -m 0644 systemd/unitree-temperature-monitor.service /etc/systemd/system/unitree-temperature-monitor.service
sudo systemctl daemon-reload
sudo systemctl enable --now unitree-temperature-monitor.service
```

### Simulated Test Mode (No Robot Hardware)

```bash
.venv/bin/python test_dashboard_3d.py
```

---

## Project Structure

```text
Unitree-temperature-monitor/
├── dashboard_3d.py               # Main Flask + Socket.IO web controller (port 8081)
├── g1_remote_control.py          # G1 RC combos (MC >8.6.0.0), Drive Pad, LocoClient & Arm RPC
├── g1_camera_manager.py          # Head camera streaming (VideoClient)
├── xr_teleop_manager.py          # Optional Meta Quest 3 XR Teleoperate manager
├── robots/                       # Multi-robot abstraction (g1, h2/h2x, r1, h1)
├── nav/                          # Livox SDK2 bridge, SLAM, map store, A* planner, obstacle avoidance, missions
├── voice/                        # Offline sherpa-onnx ASR, custom wake word, parser, motion primitives, TTS/LED
├── templates/                    # Web UI HTML + operator Help modal
├── assets/                       # Offline Three.js / Socket.IO, URDFs, STL meshes, nav/voice UI JS
├── scripts/
│   └── download_voice_models.sh  # Downloads Silero VAD + sherpa-onnx streaming English model
├── systemd/
│   └── unitree-temperature-monitor.service
├── tests/
│   └── test_controller_suite.py  # Automated unit & API test suite
├── docs/                         # Architecture & plans (waypoint nav, onboard voice, follow me)
├── run_g1.sh                     # Boot launcher (waits for network interface)
├── INSTALL.md                    # Full installation guide for a new robot
└── README.md
```

---

## Running Tests

```bash
PYTHONPATH=. .venv/bin/pytest -q tests/test_controller_suite.py
```

## License

MIT License
