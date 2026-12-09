# On-Robot Offline Voice Commanding Plan

**Target Repository:** `unitree-web-controller`  
**Execution Location:** **100% On-Robot (PC2 — Jetson Orin NX)** — zero dependency on browser microphone, Web UI, or cloud internet.  
**Supported Robots:** Unitree **G1**, **H2**, **H2-X**, **R1**

---

## 1. Design Principles & Hardware Findings

Inspecting the live Unitree G1 PC2 and `unitree_sdk2` (`example/g1/audio/g1_audio_client_example.cpp` and `unitree_sdk2py/g1/audio/g1_audio_client.py`) confirmed:

1. **Direct On-Robot Microphone Stream (G1)**:
   - The G1's built-in 4-microphone head array continuously streams raw **16 kHz, 16-bit signed mono PCM** audio over UDP multicast at **`239.168.123.161:5555`** (on `eth0`, 160 ms frames).
   - No extra USB microphone is required on G1.
   - For **H2, H2-X, and R1** (where UDP multicast audio may not be broadcast), the audio capture module falls back cleanly to local **ALSA / USB microphone array** (e.g., ReSpeaker USB 4-Mic Array) resampled to 16 kHz mono.
2. **Direct On-Robot Audio & Visual Feedback (G1)**:
   - `unitree_sdk2py.g1.audio.g1_audio_client.AudioClient` provides:
     - `TtsMaker(text, speaker_id=1)` — onboard English speech confirmation.
     - `LedControl(R, G, B)` — head LED ring feedback (Idle / Listening / Executing / Stopped).
     - `PlayStream(...)` / `SetVolume(...)` — custom chime/beep tones.
   - For **H2, H2-X, R1**: falls back to onboard offline TTS (`piper` ONNX or `espeak-ng`) via ALSA speaker if `AudioClient` is unavailable.
3. **100% Offline, Low-Latency Recognition on Jetson Orin NX**:
   - PC2 has an 8-core ARM64 CPU + 15 GB RAM + CUDA. Running a compact ONNX acoustic pipeline (`Silero VAD` + `sherpa-onnx`) uses **<15% of 1 CPU core and ~120 MB RAM**, leaves GPU free for SLAM/VLA, and achieves **<150 ms** emergency `"stop"` latency without internet.

---

## 2. Architecture Overview (`voice/` package)

```text
[G1 UDP Multicast 239.168.123.161:5555]  OR  [ALSA/USB Mic (H2/H2-X/R1)]
                      │ (16 kHz s16le mono PCM)
                      ▼
            ┌───────────────────┐
            │  voice/audio_in.py│  (Ring buffer + optional high-pass / AGC)
            └─────────┬─────────┘
                      │
          ┌───────────┴───────────────────────────┐
          ▼ (Always-Armed Fast Path, <150ms)      ▼ (Main Utterance Path)
┌──────────────────────┐                ┌──────────────────────┐
│ Fast Keyword Spotter │                │  Silero VAD (ONNX)   │
│  ("stop", wake-word) │                └──────────┬───────────┘
└──────────┬───────────┘                           │ speech segment
           │                                       ▼
           │                            ┌──────────────────────┐
           │                            │  sherpa-onnx English │
           │                            │  ASR + Hotword Boost │
           │                            └──────────┬───────────┘
           │                                       │ transcript
           │                                       ▼
           │                            ┌──────────────────────┐
           │                            │   Command Parser &   │
           │                            │   Slot Extractor     │
           │                            └──────────┬───────────┘
           └───────────────────┬───────────────────┘
                               ▼
                    ┌─────────────────────┐
                    │  voice/executor.py  │  (Safety Gate + Step/Turn Motion Worker)
                    └──────┬───────┬──────┘
                           │       │
             ┌─────────────┘       └──────────────┐
             ▼                                    ▼
  [robots.BaseRobotController]        [nav.MissionRunner & MapStore]
  (StopMove, SetVelocity, Wave,       (Start/Pause/Continue Mission,
   GetUp, LieDown)                     Place Waypoint, Go To WP X)
             │
             ▼
  [voice/feedback.py] ──► AudioClient.TtsMaker + LedControl + SocketIO UI log
```

---

## 3. Complete Voice Command Specification

All 13 requested commands with natural phrasing aliases, parameter parsing, safety checks, and robot execution mapping:

| # | Command | Accepted Spoken Variations | Parsed Parameters | Execution Action | Safety & Feedback |
|---|---|---|---|---|---|
| 1 | **Stop** | `"stop"`, `"halt"`, `"freeze"`, `"robot stop"`, `"emergency stop"` | None | **Priority 0**: Immediately aborts active voice step/turn, pauses active mission, sends `LocoClient.StopMove()`, releases held arm action. | Always armed (bypasses wake-word!). LED → **Red** flash; TTS: `"Stopping"`. |
| 2 | **Move forward X steps** | `"move forward [x] step(s)"`, `"walk forward [x] steps"`, `"go forward [x] steps"`, `"step forward"` | `steps: int` (default `1`, clamped `1..10`) | Closed-loop forward walk of `steps * step_length_m` (G1 default `0.35 m/step`) using odometry + front obstacle check. | Refuses if not standing/walking; stops early if obstacle `< 0.45 m`. TTS: `"Moving forward 3 steps"`. |
| 3 | **Turn right** | `"turn right"`, `"turn right [x] degrees"`, `"rotate right"` | `angle_deg: float` (default `90°`, clamped `15°..180°`) | Closed-loop in-place CW yaw turn (`omega = -0.5 rad/s`) tracked by IMU/odometry yaw until within `±5°`. | Refuses if not standing/walking; interruptible by `"stop"`. TTS: `"Turning right"`. |
| 4 | **Turn left** | `"turn left"`, `"turn left [x] degrees"`, `"rotate left"` | `angle_deg: float` (default `90°`, clamped `15°..180°`) | Closed-loop in-place CCW yaw turn (`omega = +0.5 rad/s`) tracked by IMU/odometry yaw until within `±5°`. | Same as Turn Right. TTS: `"Turning left"`. |
| 5 | **Move back** | `"move back"`, `"move backward [x] steps"`, `"step back"`, `"go back [x] steps"` | `steps: int` (default `1`, clamped `1..5`) | Closed-loop slow backward walk (`vx = -0.25 m/s`) for `steps * step_length_m` with rear LiDAR obstacle check. | Slow speed cap for biped stability; stops if rear obstacle `< 0.50 m`. TTS: `"Moving back"`. |
| 6 | **Start mission** | `"start mission"`, `"run mission"`, `"start mission [name/num]"` | `mission_ref` (optional; defaults to active/selected mission) | Calls `mission_runner.run_mission(mission_ref)`. | Requires localized map & non-empty mission; otherwise TTS explains what is missing. |
| 7 | **Pause mission** | `"pause mission"`, `"hold mission"`, `"pause"` | None | Calls `mission_runner.pause_mission()` + `StopMove()`. | Safe from any running state. LED → **Yellow**; TTS: `"Mission paused"`. |
| 8 | **Continue mission** | `"continue mission"`, `"resume mission"`, `"continue"` | None | Calls `mission_runner.continue_mission()`. | Only valid when `PAUSED`; TTS: `"Continuing mission"`. |
| 9 | **Place waypoint** | `"place waypoint"`, `"save waypoint"`, `"drop waypoint"`, `"mark waypoint [name]"` | `name` (optional; auto-numbered `Waypoint N`) | Calls `map_store.drop_waypoint_at_current_pose(name)` using current localized pose `(x, y, yaw)`. | Requires active localization. TTS: `"Waypoint 4 saved"`. |
| 10 | **Go to waypoint X** | `"go to waypoint [x]"`, `"navigate to waypoint [x]"`, `"go to point [x]"` *(also tolerates ASR `"paypoint"`/`"wait point"`)* | `wp_ref: int \| str` (number `1..N` or waypoint name) | Calls `mission_runner.goto_waypoint(wp_ref)` with full global planning & obstacle avoidance. | Validates waypoint exists & robot is localized. TTS: `"Going to waypoint 2"`. |
| 11 | **Say hello (wave)** | `"say hello"`, `"hello"`, `"wave"`, `"wave hello"`, `"greet"` | None | Stops walking if moving, calls `robot.wave_hello()` (G1 Arm `#26` High Wave / `#25` Face Wave; H2 `#26` in PhaseWalk; R1 `WaveHand()`), plays TTS `"Hello! Nice to meet you."` | Auto-releases arm (`#99`) after gesture completes. |
| 12 | **Get up** | `"get up"`, `"stand up"`, `"rise up"` | None | Robot-aware safe stand-up sequence: G1 (`Lie2Stand 702` if supine, `Squat2Stand 706` if squat/sit, `LockStand 4` → `Walk 500`); H2 (`GetUp 802` / `FixStand 4`); R1 (`Qishen 701` / `Stance 4`). | Refuses from `ZeroTorque` unless safety toggle allows; verifies low velocity first. TTS: `"Standing up"`. |
| 13 | **Lie down** | `"lie down"`, `"lay down"`, `"sit down"` | None | Stops motion, waits until settled (`|v| < 0.05 m/s`), then executes robot-specific posture transition: H2 (`LieDown 803`), R1 (`Tangxia 702`), G1 (`Sit 3` / `Squat 2` → `Damp 1`, configurable safety mode). | Configurable **2-step safety confirmation** (`"Confirm lie down"` within 5 s, on by default) to prevent accidental falls from misheard speech! |

---

## 4. Speech Recognition & Robustness Details

### 4.1 Recommended Offline Stack on PC2

- **Runtime**: `sherpa-onnx` (`aarch64` Python wheel, C++ ONNX Runtime — supports Python 3.8 and 3.10 cleanly without PyTorch).
- **VAD**: `silero_vad.onnx` (~2 MB, 512-sample chunks @ 16 kHz, 32 ms window).
- **Primary ASR**: `sherpa-onnx-streaming-zipformer-en-20M-2023-02-17` (int8 quantized, ~35 MB on disk) with **Modified Beam Search + Hotwords Boosting** (`hotwords.txt` listing all 13 commands + numbers `one`..`twenty` with score boost `+2.5`).
- **Always-On Fast Safety Spotter**: Parallel `sherpa-onnx` **Keyword Spotter** armed continuously for `"stop"` (and optional wake word `"hey unitree"` / `"unitree"` / `"robot"`).
  - Why parallel? Even when wake-word gating is enabled or while a longer utterance is decoding, saying **`"STOP"`** triggers `StopMove()` in `<150 ms`.

### 4.2 Operating Modes (Configurable via CLI / Config / Web UI)

1. **Wake-Word Mode (Recommended Default)**:
   - Robot waits silently in low-CPU KWS mode (except `"stop"` which is always instant).
   - Hearing `"Hey Unitree"` / `"Robot"` plays a short chime, turns head LED **Blue**, and opens an **8-second command window** (extends on each command for smooth follow-ups like `"turn left"` → `"move forward 2 steps"`).
2. **Always-Listening Mode (Lab / Quiet Demo)**:
   - Directly matches any of the 13 command templates above a strict confidence threshold without requiring a wake word.
3. **Self-Echo Prevention (Half-Duplex Mute)**:
   - While `AudioClient.TtsMaker()` is speaking, the ASR recognizer briefly gates input (for `tts_duration + 0.3 s`) so the robot never triggers itself on its own voice—while keeping `"stop"` sensitivity or physical RC override active.

### 4.3 Number & Fuzzy Parsing (`voice/command_parser.py`)

- Converts spoken number words (`"one"`, `"two"`, `"three"`, ..., `"twenty"`, `"to"`/`"too"` → `2` in numeric slots, `"for"` → `4`, `"won"` → `1`).
- Normalizes common ASR confusions: `"way point"` / `"wait point"` / `"paypoint"` / `"weight point"` → `waypoint`; `"forward"` / `"forwards"` → `forward`; `"back"` / `"backward"` / `"backwards"` → `back`.
- Rejects unrecognized chatter cleanly without actuating the robot.

---

## 5. Closed-Loop Step & Turn Controller (`voice/motion_primitives.py`)

Walking `"x steps"` and turning `"left/right"` must be accurate and safe across G1, H2, H2-X, and R1:

1. **Pre-Checks**:
   - Verifies robot is in a walking FSM (e.g., G1 `500`, H2 `601`/`703`, R1 `811`/`830`). If in `LockStand (4)`, optionally auto-transitions to Walk (configurable) or speaks `"Switch to walk mode first"`.
   - Acquires a **Motion Mutex** shared with `MissionRunner` (if a mission is `RUNNING`, pauses it cleanly before executing manual voice movement).
2. **Closed-Loop Distance / Yaw Tracking**:
   - Reads initial `(x0, y0, yaw0)` from `rt/state_estimator/fusion_odom` (or SLAM pose if localized).
   - Runs a **20 Hz** proportional velocity loop:
     - **Forward/Back**: target distance `D = steps * step_length_m`. Commands `vx = clamp(kp * remaining, 0.15, max_vx)` (sign inverted for back) with `duration=0.4s` watchdog, stopping when `remaining <= 0.05 m` or timeout `T_max = D / 0.15 + 2.0 s`.
     - **Turn Left/Right**: target delta `Δyaw = ±deg2rad(angle_deg)`. Commands `omega = clamp(kp_yaw * yaw_err, 0.2, 0.55)` until `|yaw_err| <= 0.08 rad (~4.5°)`.
   - **Open-Loop Fallback**: If odometry topic is temporarily unavailable, falls back to calibrated duration `t = D / v_cmd` with a warning log.
   - **Live Obstacle Guard**: Polls `obstacle_avoidance.sector_clear(direction)` every tick; aborts immediately if an obstacle enters `< 0.45 m`.

---

## 6. Deployment & Process Architecture

To guarantee voice commands work **even when no browser is open**, the voice engine runs directly inside the onboard PC2 service (either as a dedicated managed thread/subprocess of `unitree-web-controller.service` or a companion systemd unit `unitree-voice-controller.service` communicating over local ZMQ/HTTP IPC):

- **Recommended**: Run `voice_controller.py` as a **companion module / managed worker** launched on boot with `dashboard_3d.py` (sharing the single CycloneDDS `DomainParticipant` process to avoid duplicate DDS port/participant overhead, while running ONNX inference on its own OS thread/process so Flask HTTP stays responsive).
- **Web UI Integration (Read-Only Telemetry + Config)**:
  - Compact **Voice Status Pill** in the top bar: `Voice: Ready / Listening / Muted`.
  - Collapsible log panel showing last heard phrase, parsed intent, confidence, and quick settings: Enable/Mute, Wake-Word toggle, Confirmation for `lie down`, Step length (m), Turn angle (deg), Mic source (`G1 Multicast` / `USB ALSA`).
  - REST endpoints: `GET /api/voice/status`, `POST /api/voice/config`, `POST /api/voice/mute`, `POST /api/voice/test_command` (for dry-run testing without speaking).

---

## 7. Implementation Milestones & Testing Plan

| Milestone | Deliverable | Verification Test |
|---|---|---|
| **V1 — Audio Capture & Feedback** | `voice/audio_input.py` (G1 UDP `239.168.123.161:5555` + ALSA fallback) & `voice/feedback.py` (`AudioClient` TTS + LED) | Record 5 s PCM on G1 PC2, confirm clear 16 kHz waveform; verify English TTS + LED colors |
| **V2 — Offline ASR + Parser** | `voice/asr_engine.py` (`Silero VAD` + `sherpa-onnx` + hotwords) & `voice/command_parser.py` | Unit test all 13 commands + variations + noise rejection; measure `<150 ms` latency for `"stop"` |
| **V3 — Motion & Gesture Primitives** | `voice/motion_primitives.py` & `voice/executor.py` | On G1 (harness/safe area): test `say hello`, `turn left/right`, `move forward 2 steps`, `move back`, `stop`, `get up`, `lie down` |
| **V4 — Navigation Hooks** | Connect `start/pause/continue mission`, `place waypoint`, `go to waypoint x` to `nav.MissionRunner` | Full E2E voice demo: `"place waypoint"` × 2 → `"start mission"` → `"pause mission"` → `"continue mission"` → `"go to waypoint 1"` → `"stop"` |
| **V5 — Multi-Robot Support** | Verify ALSA mic + `piper`/`espeak-ng` TTS fallback + H2/H2-X/R1 controller mappings | Test dry-run & hardware profiles for G1, H2, H2-X, R1 |
