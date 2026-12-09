# Implementation Plan: Voice-Triggered "Follow Me" Mode

## 1. Objective & Requirements

Add a simple, safe, 100% on-robot **"Follow Me"** capability for Unitree humanoid robots (**G1**, **H2**, **H2-X**, **R1**) running on PC2:

- **Voice trigger:** Activated verbally after the wake word (e.g., **`"robot, follow me"`**, or with any user-recorded custom wake word).
- **Target selection:** Detect humans in the onboard head camera field of view (FoV) and lock onto the **closest human**.
- **Following behavior:** Follow the tracked human smoothly while maintaining an approximate standoff distance of **1.2 m** (configurable, default `1.20 m`).
- **Immediate safety stop:** Instantly halted by wake-word-free **`"stop"`**, **`"<wake_word>, stop following"`**, manual RC/Drive Pad input, E-Stop/Damping, or Web UI Stop button.

---

## 2. System Architecture

```mermaid
flowchart LR
    MIC["Onboard Mic\n(G1 239.168.123.161:5555 / USB)"] --> ASR["OfflineASREngine\n(Wake word: 'robot')"]
    ASR -->|"follow me"| VM["OnboardVoiceManager"]
    VM -->|"start / stop"| FC["FollowMeController\n(20 Hz Loop)"]

    CAM["G1CameraManager\n(D435i / VideoClient RGB)"] --> DET["PersonDetector\n(ONNX YOLOv8n via cv2.dnn)"]
    DET -->|"Person BBoxes"| TRK["ClosestTargetTracker\n(Closest Human + Lock)"]
    LIDAR["LidarBridge\n(Livox MID-360 / Depth)"] --> DIST["DistanceEstimator\n(LiDAR Bearing Fusion / Depth / Pinhole)"]
    DET --> DIST
    DIST --> TRK
    TRK -->|"distance d, bearing θ, state"| FC

    LIDAR --> OBS["LocalObstacleAvoider\n(Target-Masked Safety Envelope)"]
    OBS --> FC
    FC -->|"vx, vy, omega"| BOT["BaseRobotController\n(rt/wirelesscontroller / LocoClient)"]
    FC -->|"TTS & LED"| FB["OnboardVoiceFeedback"]
    FC -->|"Status & BBox Overlay"| UI["Web UI & API\n(/api/follow/*)"]
```

---

## 3. Proposed Modules & File Layout

```text
follow/
├── __init__.py
├── person_detector.py     # Lightweight offline ONNX person detector (cv2.dnn YOLOv8n / MobileNet-SSD + HOG fallback)
├── distance_estimator.py  # 3-tier metric range fusion: LiDAR bearing -> D435i depth -> monocular pinhole
├── target_tracker.py      # Closest-human acquisition, IoU + spatial lock, target-loss state machine
├── follow_controller.py   # 20 Hz humanoid velocity loop (1.2 m target), obstacle gating, safety hooks
└── routes.py              # Flask blueprint: /api/follow/status, /start, /stop, /config
scripts/
└── download_follow_models.sh  # Downloads compact ONNX person-detection model (~6–12 MB) to models/vision/
```

Existing files to update when implementing:
- [voice/command_parser.py](file:///home/unitree/Unitree-temperature-monitor/voice/command_parser.py) — add `follow_me` and `stop_follow` intents + hotwords
- [voice/voice_manager.py](file:///home/unitree/Unitree-temperature-monitor/voice/voice_manager.py) — wire `follow_controller` into `execute_intent()` and Priority 0 `"stop"`
- [g1_camera_manager.py](file:///home/unitree/Unitree-temperature-monitor/g1_camera_manager.py) — expose shared decoded RGB frames & optional bbox overlay stream
- [dashboard_3d.py](file:///home/unitree/Unitree-temperature-monitor/dashboard_3d.py) — initialize `FollowMeController`, register `follow/routes.py`, wire RC/E-Stop cancellation hook
- [assets/js/nav_voice_ui.js](file:///home/unitree/Unitree-temperature-monitor/assets/js/nav_voice_ui.js) & [templates/index_g1.html](file:///home/unitree/Unitree-temperature-monitor/templates/index_g1.html) — Follow Me status/control card, distance slider, and Help guide updates
- [tests/test_controller_suite.py](file:///home/unitree/Unitree-temperature-monitor/tests/test_controller_suite.py) — unit tests for voice parsing, closest-human selection, distance fusion, 1.2 m control law, and safety stops

---

## 4. Detailed Component Design

### 4.1 Voice Command Integration
- **Hotwords (`VOICE_HOTWORDS` in `voice/command_parser.py`):**
  - `"follow me :3.0"`, `"start following :2.6"`, `"come with me :2.5"`, `"stop following :2.8"`
- **Intents:**
  - `follow_me` (Priority 1, requires wake word): matches `follow me`, `start following`, `come with me`, `follow behind me`.
  - `stop_follow` (Priority 1, requires wake word): matches `stop following`, `stop follow`, `unfollow`, `stay here`.
  - Existing `stop` (Priority 0, **no wake word required**) cancels `follow_controller.stop()` immediately alongside `motion.cancel()`, `mission_runner.pause_mission()`, and `robot.stop_move()`.
- **Spoken & LED Feedback (`OnboardVoiceFeedback`):**
  - Start: LED teal `(0, 220, 200)` + TTS *"Following you"* (or *"Scanning for you"* if no person is visible yet).
  - Target lost (> 4 s): LED amber `(255, 180, 0)` + TTS *"I lost sight of you, stopping"*.
  - Stopped: LED idle/red + TTS *"Stopped following"*.
  - Not in walk mode: TTS *"Please put the robot in walking mode first"*.

### 4.2 On-Robot Human Detection (`follow/person_detector.py`)
Runs locally on PC2 (Jetson Orin NX) at **10–15 Hz** using OpenCV (`cv2` 5.1.0 is already installed in `.venv` — no heavy PyTorch install required):

- **Primary model:** Lightweight ONNX detector (`yolov8n.onnx` exported at `320×320` or `416×416`, ~6–12 MB) loaded via `cv2.dnn.readNetFromONNX()`, filtering strictly to COCO `class_id == 0` (`person`) with `conf >= 0.45` and NMS `iou = 0.45`.
- **Fallback (offline / test mode):** OpenCV built-in `cv2.HOGDescriptor_getDefaultPeopleDetector()` so tests and bring-up work even before downloading the ONNX weights.
- **Model distribution:** Downloaded on demand into `models/vision/` (gitignored) via `scripts/download_follow_models.sh`.
- **Frame acquisition:** Reuses `G1CameraManager.fetch_frame(max_age=0.08)` so the Web UI camera viewer and Follow Me share the same camera stream with zero hardware contention.

### 4.3 Closest-Human Distance Estimation (`follow/distance_estimator.py`)
Accurate metric distance is critical to hold a reliable **1.2 m** standoff. Use a 3-tier estimator ordered by accuracy:

1. **Tier 1 — Camera Bearing + Live Livox MID-360 LiDAR Fusion (Primary on G1):**
   - Compute horizontal bearing angle $\theta$ from person bounding-box center $u_c$ and image width $W$:
     $$\theta = \operatorname{atan}\!\left(\frac{(W/2 - u_c) \cdot \tan(\text{HFoV}/2)}{W/2}\right)$$
     *(Default D435i RGB $\text{HFoV} \approx 69^\circ$; positive $\theta$ = person is to the robot's left).*
   - Query live gravity-leveled body-frame points from `LidarBridge.get_latest_scan_body(z_min=0.40, z_max=1.60)` (torso/legs band).
   - Select points within angular slice $[\theta - \Delta\theta,\; \theta + \Delta\theta]$ (where $\Delta\theta$ is clamped to `[4°, 10°]` from the inner 50% of the person bbox width) and range `[0.45 m, 6.0 m]`.
   - Take the **20th percentile radial distance** (robust against background wall points leaking past the person's shoulders) and apply an EMA filter ($\alpha = 0.35$).
2. **Tier 2 — RealSense D435i Aligned Depth (when `g1-platform` depth stream is active):**
   - Sample valid depth pixels (`0.4 m .. 6.0 m`) inside the central upper-torso ROI (center 30% width × 35% height of the bounding box) and take the median.
3. **Tier 3 — Monocular Pinhole Fallback (for H2 / H2-X / R1 without LiDAR or depth):**
   - Estimate $d \approx \frac{f_y \cdot H_{\text{ref}}}{h_{\text{px}}}$ using calibrated vertical focal length $f_y$ and reference standing height $H_{\text{ref}} = 1.70\,\text{m}$ (clamped and EMA-smoothed; flagged as `distance_source = "monocular_est"` in status).

### 4.4 Closest-Human Selection & Tracking (`follow/target_tracker.py`)
- **Acquisition (`ACQUIRING`):**
  - Evaluate all detected humans in FoV with valid distance $d \in [0.5\,\text{m}, 5.0\,\text{m}]$.
  - Select the **closest human** (`argmin(distance_m)`), breaking ties by proximity to image center.
  - Require 2 consecutive consistent detections (~150 ms) before locking to suppress single-frame false positives.
- **Target Lock (`FOLLOWING` / `HOLDING`):**
  - Match detections across frames by combined score: bounding-box IoU + predicted body-frame `(x, y)` proximity (`< 0.65 m`) + lightweight HSV torso histogram correlation.
  - Prevents abrupt switching if another person walks through the background, while allowing re-acquisition of the closest human if the locked person leaves FoV.
- **Target Loss Recovery (`SEARCHING` → `LOST_PAUSED`):**
  - `0.0 – 0.6 s` occluded: coast briefly with zero linear velocity (`vx = 0`) waiting for re-detection.
  - `0.6 – 4.0 s` lost: stop forward motion (`vx = 0`) and gently turn in place ($\pm 0.25\,\text{rad/s}$) toward the last-known bearing sign (`sign(last_theta)`), capped at ±45° scan.
  - `> 4.0 s` lost: stop completely, announce *"I lost sight of you, pausing follow mode"*, and remain in `SEARCHING_IDLE` (automatically resumes if a human steps back in front, or exits after `30 s` timeout).

### 4.5 Closed-Loop Following Controller & Safety (`follow/follow_controller.py`)
Runs on a dedicated **20 Hz** daemon thread when active:

- **Control Law (Target Standoff $d^* = 1.20\,\text{m}$):**
  - **Distance deadband:** `1.05 m <= d <= 1.35 m` → `vx = 0.0` (robot stands stably without stepping back and forth).
  - **Forward tracking (`d > 1.35 m`):**
    $$v_x = \operatorname{clamp}\big(k_v \cdot (d - d^*),\; 0.0,\; v_{x,\max}\big)$$
    Default $k_v = 0.45\,\text{s}^{-1}$, $v_{x,\max} = 0.45\,\text{m/s}$ (capped by `robot.profile.nav_limits.max_vx`).
  - **Close-proximity protection (`d < 1.05 m`):**
    - `0.85 m <= d < 1.05 m`: hold position (`vx = 0.0`).
    - `d < 0.85 m`: hard-stop forward motion (`vx = 0.0`). Optional gentle step-back (`-0.12 m/s`, **disabled by default**) only if explicitly enabled in config **and** `LocalObstacleAvoider.sector_clear("rear")` reports `> 0.9 m` clearance.
  - **Heading alignment:**
    - Yaw deadband: $|\theta| < 6^\circ$ → $\omega = 0.0$.
    - Otherwise $\omega = \operatorname{clamp}(k_\omega \cdot \theta,\; -\omega_{\max},\; \omega_{\max})$ with $k_\omega = 0.9$, $\omega_{\max} = 0.55\,\text{rad/s}$.
    - **Biped turn-in-place rule:** if $|\theta| > 35^\circ$, set $v_x = 0.0$ until aligned to prevent wide unstable arcs.
  - **Acceleration slew-rate limiter:** limit $|\Delta v_x| \le 0.40\,\text{m/s}^2$ and $|\Delta \omega| \le 0.80\,\text{rad/s}^2$ per tick for smooth humanoid balance.
- **Obstacle Avoidance Integration:**
  - Read live LiDAR points from `LocalObstacleAvoider.get_obstacle_points_body()`.
  - Mask out points belonging to the locked human's cluster (`|angle - theta| < 12°` and `|range - d| < 0.45 m`) so the target person is not misclassified as a blocking wall.
  - Apply the 3-zone safety check on all remaining obstacle points:
    - Any non-target obstacle within `critical_stop_dist` (`0.55 m`) in front cone → immediate `vx = 0.0` (allow yaw only) + amber LED.
    - Non-target obstacle in caution zone (`0.55 m .. 1.10 m`) → scale `vx` linearly down and bias small lateral/yaw avoidance away from obstacle side.
- **Transport & Preconditions:**
  - Verify `robot.ensure_walk_ready(auto_enter_walk=...)` before issuing velocity commands.
  - Send velocity via `robot.move(vx, vy, omega)` (on G1, uses `rt/wirelesscontroller` so motion works reliably in FSM 500/501/801/802).
  - Always send a clean zero-velocity tail (`robot.stop_move()`) on stop, pause, E-Stop, or thread exit.
- **Mutual Exclusion & Instant Overrides:**
  - Starting Follow Me automatically pauses any active waypoint mission and cancels voice step primitives.
  - Any manual Drive Pad joystick input, RC command, E-Stop/Damping, waypoint mission start, or Priority 0 voice `"stop"` immediately terminates Follow Me.

---

## 5. REST API & Web UI Integration

### REST Endpoints (`follow/routes.py`)
| Method | Endpoint | Purpose |
|---|---|---|
| `GET` | `/api/follow/status` | State (`idle`/`acquiring`/`following`/`holding`/`searching`/`blocked`), target distance, bearing, FPS, distance source, locked bbox, config |
| `POST` | `/api/follow/start` | Start Follow Me from Web UI (optional `{"target_distance_m": 1.2}`) |
| `POST` | `/api/follow/stop` | Immediately stop Follow Me and halt robot |
| `POST` | `/api/follow/config` | Update `target_distance_m` (`0.8 – 2.5 m`, default `1.2`), `max_speed_mps` (`0.15 – 0.65`), `allow_backup` (`false`) |

### Web UI Additions
- **Voice & Navigation Panel:** Compact **Follow Me** status badge (`Idle / Following @ 1.24 m / Holding / Searching`), **Start / Stop Follow Me** button, and **Target Distance** slider (default `1.2 m`).
- **Camera Preview Overlay (Optional toggle):** Draw green bounding box + live distance (`1.22 m`) and bearing (`+4°`) on the locked human, and gray boxes on other detected humans.
- **Help Modal:** Add `"robot, follow me"` and `"stop"` / `"robot, stop following"` to the **Voice Commands** operator tab.

---

## 6. Phased Implementation Roadmap

### Phase 1 — Detection & Distance Fusion (Offline Bench Test)
1. Create `scripts/download_follow_models.sh` to fetch compact ONNX person detector (`yolov8n.onnx` / MobileNet-SSD) into `models/vision/`.
2. Implement `follow/person_detector.py` (ONNX via `cv2.dnn` + HOG fallback) and benchmark inference latency on Jetson Orin NX PC2 (target `< 45 ms/frame`).
3. Implement `follow/distance_estimator.py` fusing `G1CameraManager` RGB bbox bearing with `LidarBridge` MID-360 points (+ D435i depth & pinhole fallbacks).
4. Verify live on G1 while stationary: stand at `1.0 m`, `1.2 m`, `2.0 m`, and `3.0 m` in front of the robot and verify reported distance is within `±0.10 m`.

### Phase 2 — Target Tracker & 20 Hz Controller
1. Implement `follow/target_tracker.py` (closest-human acquisition, lock persistence, search/loss state machine).
2. Implement `follow/follow_controller.py` (1.2 m deadband control law, slew-rate limiting, target-masked `LocalObstacleAvoider`, walk-mode gate, clean stop tail).
3. Add unit & concurrency tests in `tests/test_controller_suite.py` (closest-human selection among multiple people, distance deadband at 1.2 m, obstacle stop, target-loss behavior, zero deadlock under concurrent status polls).

### Phase 3 — Voice, API & Web UI Integration
1. Add `follow_me` and `stop_follow` intents + hotwords to `voice/command_parser.py` and wire them in `voice/voice_manager.py` (including Priority 0 `"stop"` cancellation).
2. Register `follow/routes.py` in `dashboard_3d.py` and hook RC Drive Pad / E-Stop / Mission Runner mutual exclusion.
3. Add the **Follow Me** card, distance slider, optional bbox overlay, and Help guide entry in the Web UI.

### Phase 4 — Live G1 Field Validation
1. **Stationary dry-run (`max_speed_mps = 0`):** Say `"robot, follow me"` and verify TTS confirmation, target lock on closest person, live distance readout (~1.2 m), and instant cancellation on `"stop"`.
2. **Low-speed live walk (`max_speed_mps = 0.25`):** Walk slowly straight ahead, pause (confirm robot settles cleanly at ~1.2 m), turn left/right gently, step aside to test target-loss stop, and verify a second person walking further away does not steal target lock.
3. **Obstacle safety test:** Place a chair/box beside the path and confirm robot slows/stops safely without colliding.
4. **Nominal speed tuning (`max_speed_mps = 0.45`):** Fine-tune $k_v$, $k_\omega$, and camera-to-LiDAR horizontal yaw offset on G1.
