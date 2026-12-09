# New Robot Installation Guide

Step-by-step instructions to deploy **Unitree Web Controller** on a brand-new Unitree humanoid robot (**G1**, **H2**, **H2-X**, **R1**, or **H1**), including 3D motor temperature monitoring, remote control, LiDAR mapping & waypoint navigation, offline on-robot voice commanding, optional VR teleoperation, and automatic boot startup.

---

## 1. Supported Robots & Prerequisites

| Robot Flag (`UNITREE_ROBOT`) | Model | Onboard Mic | Speaker / TTS | LiDAR Navigation |
|---|---|---|---|---|
| `g1` | Unitree G1 (29-DOF) | Built-in 4-mic array (`239.168.123.161:5555`) or USB mic | Built-in (`AudioClient`) | Livox MID-360 (SDK2) / DDS |
| `h2` | Unitree H2 | USB mic (ALSA auto-detect) | `espeak-ng` / ALSA | LiDAR / DDS |
| `h2x` | Unitree H2-X | USB mic (ALSA auto-detect) | `espeak-ng` / ALSA | LiDAR / DDS |
| `r1` | Unitree R1 | USB mic (ALSA auto-detect) | `espeak-ng` / ALSA | LiDAR / DDS |
| `h1` | Unitree H1 (19-DOF) | — (3D temperature viewer) | — | — |

### Hardware & OS Assumptions
- **Onboard developer computer (PC2)**: Jetson Orin NX / x86_64 running Ubuntu 20.04 or 22.04 (Python 3.8+).
- **Robot internal Ethernet interface**: typically `eth0` on subnet `192.168.123.0/24` (e.g., PC2 = `192.168.123.164`, PC1 = `192.168.123.161`, Livox MID-360 = `192.168.123.120`).
- Internet access on PC2 during initial setup (once installed, the controller and offline voice recognition run **100% offline**).

---

## 2. Install System Packages & Verify Robot Network

SSH into the robot's developer PC (PC2) and install base system tools:

```bash
sudo apt update
sudo apt install -y \
    git curl build-essential cmake pkg-config \
    python3-venv python3-pip python3-dev \
    alsa-utils espeak-ng
```

Verify the robot's Ethernet link to PC1:

```bash
ip -4 addr show dev eth0
ping -c 3 192.168.123.161
```

> **Note:** If your robot uses a different Ethernet interface name (e.g., `enP8p1s0` or `enp3s0`), substitute it wherever `eth0` appears below.

---

## 3. Clone the Repositories

```bash
cd ~
git clone https://github.com/Autodiscovery/unitree-web-controller.git Unitree-temperature-monitor
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
```

> If you clone into a directory name other than `~/Unitree-temperature-monitor`, update `WorkingDirectory` and `ExecStart` in the `systemd` unit file in Step 8.

---

## 4. Create the Python Virtual Environment & Install Dependencies

```bash
cd ~/Unitree-temperature-monitor
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip wheel setuptools
```

### Install `cyclonedds` & `unitree_sdk2_python`

If CycloneDDS is already installed on the robot (for example under `/usr/local` or `~/cyclonedds/install`), export `CYCLONEDDS_HOME` before installing `unitree_sdk2_python`:

```bash
# Optional: if cyclonedds fails to find headers, build CycloneDDS 0.10.2 first:
# git clone https://github.com/eclipse-cyclonedds/cyclonedds -b releases/0.10.x ~/cyclonedds
# cd ~/cyclonedds && mkdir build install && cd build
# cmake .. -DCMAKE_INSTALL_PREFIX=../install && cmake --build . --target install -j$(nproc)
# export CYCLONEDDS_HOME=~/cyclonedds/install

pip install cyclonedds==0.10.2
pip install -e ~/unitree_sdk2_python
```

### Install Controller Python Requirements

```bash
cd ~/Unitree-temperature-monitor
pip install -r requirements.txt
pip install pytest
```

---

## 5. Download Offline On-Robot Voice Models

Voice recognition runs completely offline on PC2 using **Silero VAD** + **sherpa-onnx** (`sherpa-onnx-streaming-zipformer-en-20M-2023-02-17`, ~42 MB). Models are excluded from git and downloaded with the provided script:

```bash
cd ~/Unitree-temperature-monitor
./scripts/download_voice_models.sh
./scripts/download_follow_models.sh   # Offline YOLOv8n ONNX person detector for "Follow Me"
```

Verify that both `models/voice/silero_vad.onnx` and `models/voice/sherpa-onnx-streaming-zipformer-en-20M-2023-02-17/` exist.

---

## 6. Install Livox SDK2 (Required for Live LiDAR Mapping on G1 / MID-360)

The navigation stack uses the native Livox SDK2 shared library (`/usr/local/lib/liblivox_lidar_sdk_shared.so`) to receive real-time MID-360 point clouds and IMU gravity-leveling frames directly on PC2 (even when Unitree's `lidar_driver` is stopped).

Check if it is already installed:

```bash
ls -la /usr/local/lib/liblivox_lidar_sdk_shared.so
```

If it is missing, build and install **Livox-SDK2**:

```bash
cd ~
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2
mkdir build && cd build
cmake ..
make -j$(nproc)
sudo make install
sudo ldconfig
```

Verify the MID-360 sensor is reachable on the robot subnet:

```bash
ping -c 3 192.168.123.120
```

---

## 7. Configure On-Robot Microphone & Voice Services

### Option A: Unitree G1 Onboard 4-Microphone Array & Speaker (Recommended for G1)

The G1 streams 16 kHz, 16-bit mono PCM from its head 4-mic array to UDP multicast **`239.168.123.161:5555`**, and plays TTS/LED feedback via `g1::AudioClient` (`rt/api/voice/request`).

1. Open the **Unitree Explore** mobile app connected to the robot and check **Device → Service / Firmware Status**:
   - Ensure **`vui_service`** is running and updated to **`>= 2.1.0.90`** (minimum SDK spec `>= 2.0.3.8`; `2.1.0.90` verified).
   - Ensure **`Vui Module`** (upper-body audio MCU firmware) is **`>= 2.0.0.3`**.
2. **Put the robot into Wake-up / Voice Assistant Mode** (via the Unitree Explore app or remote `R1 + R2 + Y`).
   - **Important:** When the robot is not in Wake-up / Voice Mode, `vui_service` transmits **0 packets** on `239.168.123.161:5555` even though `vui_service` is running and speaker TTS works.
3. Once started, confirm live audio in the Web UI Voice panel or via:
   ```bash
   curl -s http://127.0.0.1:8081/api/voice/status | python3 -m json.tool
   ```
   Look for `"audio_live": true` and increasing `"mcast_packets"`.

### Option B: USB Microphone on PC2 (H2, H2-X, R1, or G1 Fallback)

- Plug any standard USB microphone into PC2.
- Verify Linux detects it:
  ```bash
  arecord -l
  ```
- The controller ignores silent Jetson APE dummy XBAR devices and **automatically detects hot-plugged USB microphones** with no restart required.

### Customizing the Wake Word
- Default wake word: **`robot`** (e.g., *"robot, say hello"*, *"robot, move forward 2 steps"*).
- Emergency **`stop`** works immediately at any time without the wake word.
- To record your own custom wake word, open the **Voice** panel in the Web UI and click **Record on Robot Mic (3s)** (stored persistently in `~/unitree_maps/voice_wake_words/`).

---

## 8. Install as a System Service (Auto-Start on Boot)

1. Edit `systemd/unitree-temperature-monitor.service` if you need to change the robot model, network interface, username, or install path:
   - Set `Environment=UNITREE_ROBOT=g1` (options: `g1`, `h2`, `h2x`, `r1`, `h1`)
   - Set `Environment=UNITREE_INTERFACE=eth0`
   - Update `User`, `Group`, `HOME`, `WorkingDirectory`, and `ExecStart` if the Linux user is not `unitree`.

2. Install and enable the service:

```bash
cd ~/Unitree-temperature-monitor
chmod +x run_g1.sh scripts/download_voice_models.sh
sudo install -m 0644 systemd/unitree-temperature-monitor.service /etc/systemd/system/unitree-temperature-monitor.service
sudo systemctl daemon-reload
sudo systemctl enable --now unitree-temperature-monitor.service
```

3. Check service status and live logs:

```bash
sudo systemctl status unitree-temperature-monitor.service
sudo journalctl -u unitree-temperature-monitor.service -f
```

Useful service management commands:

```bash
sudo systemctl restart unitree-temperature-monitor.service   # Restart after config/code changes
sudo systemctl stop unitree-temperature-monitor.service      # Stop temporarily
sudo systemctl disable unitree-temperature-monitor.service   # Disable auto-start on boot
```

---

## 9. Optional: XR / VR Teleoperation Setup (Meta Quest 3 on G1)

Skip this section if you do not plan to use VR teleoperation from the Web UI.

XR Teleop runs in an isolated Python 3.10 environment (`unitree_teleop`) alongside `~/unitree_robotics_suite`:

1. Install **micromamba** (or conda/mamba) and create the `unitree_teleop` environment:
   ```bash
   micromamba create -n unitree_teleop -y python=3.10 pinocchio=3.1.0 -c conda-forge
   micromamba run -n unitree_teleop pip install casadi vuer==0.0.60 cyclonedds==0.10.2 pyzmq
   micromamba run -n unitree_teleop pip install -e ~/unitree_sdk2_python
   ```
2. Install `teleimager` and `televuer` from your Unitree XR teleoperation repository (`~/unitree_robotics_suite`).
3. Generate self-signed TLS certificates for Vuer WebXR (`https://<PC2-IP>:8012`):
   ```bash
   mkdir -p ~/.config/xr_teleoperate
   openssl req -x509 -newkey rsa:2048 -nodes \
       -keyout ~/.config/xr_teleoperate/key.pem \
       -out ~/.config/xr_teleoperate/cert.pem \
       -days 3650 -subj "/CN=unitree-g1"
   ```
4. If your Quest 3 IP or mamba paths differ from the defaults, set these environment variables in `/etc/systemd/system/unitree-temperature-monitor.service`:
   - `XR_QUEST_IP` (default: `192.168.123.217`)
   - `XR_TELEOP_PYTHON` (default: `/home/unitree/.local/share/mamba/envs/unitree_teleop/bin/python`)
   - `XR_TELEOP_LIBGOMP` (default: `/home/unitree/.local/share/mamba/envs/unitree_teleop/lib/libgomp.so.1`)

---

## 10. Verification & Smoke Tests

### 1. Run the Automated Test Suite

```bash
cd ~/Unitree-temperature-monitor
PYTHONPATH=. .venv/bin/pytest -q tests/test_controller_suite.py
```

All tests should pass (`41 passed`).

### 2. Verify Live Endpoints on PC2

```bash
# Web UI HTTP check (should return 200)
curl -s -o /dev/null -w "HTTP %{http_code}\n" http://127.0.0.1:8081/

# Voice & microphone status
curl -s http://127.0.0.1:8081/api/voice/status | python3 -m json.tool

# Navigation & LiDAR status
curl -s http://127.0.0.1:8081/api/nav/status | python3 -m json.tool
```

### 3. Open the Web UI

From any browser on the same network as the robot, open:

```text
http://<ROBOT_PC2_IP>:8081
```
(Default G1 PC2 address: `http://192.168.123.164:8081`)

Click **Help** in the top bar for operator procedures (remote control combos, LED color meanings, waypoint missions, VR teleop, voice commands, and field troubleshooting).

---

## 11. Troubleshooting a New Installation

| Symptom | Cause & Fix |
|---|---|
| **3D view loads, but no motor temperatures / pose** | Verify `UNITREE_INTERFACE` matches the robot's Ethernet NIC (`ip -4 addr`), verify `ping 192.168.123.161`, and confirm `unitree_sdk2py` is installed inside `.venv`. |
| **Navigation map is blank / 0 LiDAR points** | Confirm Livox SDK2 is installed (`/usr/local/lib/liblivox_lidar_sdk_shared.so`) and `ping 192.168.123.120` succeeds. Check `journalctl` for `[LidarBridge] Livox SDK2 active`. |
| **Voice says `No live microphone packets detected`** | On G1: verify `vui_service >= 2.1.0.90` and enable **Wake-up / Voice Mode** in the Unitree Explore app. On H2/H2-X/R1: plug a USB mic into PC2 and check `arecord -l`. |
| **Drive Pad joystick does not move the robot** | Ensure the robot is standing in **Running Mode (`R2 + A` 2s)** or **Regular Mode (`R1 + X` / `R1 + Y`)**, and that E-Stop / Damping is not engaged. |
| **Cannot open port `8081` from laptop** | Check firewall (`sudo ufw allow 8081/tcp`) and verify both devices are on the `192.168.123.x` subnet or bridged router. |
