# Waypoint Following Navigation & Multi-Robot Architecture Plan

**Target Repository:** `unitree-web-controller`  
**Supported Robots:** Unitree **G1**, **H2**, **H2-X**, **R1** (plus legacy **H1**)  
**Reference Implementation Analyzed:** `unitree_ui` (`docs/slam.md`, `src/ui/components/mapping-page.ts`, `src/ui/components/action-bar.ts`, `docs/r1_action_list.md`)  
**Target Compute:** Onboard PC2 (Jetson Orin NX, Ubuntu 20.04 aarch64, ROS 2 Foxy, CycloneDDS 0.10.2, Livox MID-360 / Unitree L2 LiDAR, RealSense D435i)

---

## 1. Architectural Strategy & Key Findings

Inspecting both `unitree_ui` and the live G1 PC2 environment revealed two critical design facts:

1. **What to adopt from `unitree_ui`**:
   - The proven **3-step operator UX**: `Step 1: Mapping -> Step 2: Localization -> Step 3: Navigation / Missions`.
   - Three.js 3D point-cloud viewport with render-driven pose smoothing (`lerp` at 60 FPS over 20 Hz odometry) and click-and-drag pose/waypoint placement (`(x, y, yaw)` in `[-pi, pi]`).
   - Portable **Map Bundle** format (`metadata.json`, `map.pcd`, `map.pgm`, `map.txt`) with `.zip` import/export.
   - Per-robot FSM transition tables and grey-out guards (especially H2 silent-drop rules and R1 `white_list` / `SetVelocity` 7105 behavior).

2. **What must differ for Humanoids (G1, H2, H2-X, R1)**:
   - `unitree_ui`'s SLAM page relies on Go2's proprietary `uslam_server` (`rt/uslam/*`), which does **not** run on G1/H2/R1 PC2.
   - On this G1 PC2, we have direct access to:
     - **Livox MID-360 LiDAR** (`192.168.123.120`, `liblivox_lidar_sdk_shared.so` installed)
     - **Intel RealSense D435i** (USB, depth + RGB)
     - **Onboard state estimator odometry** (`rt/state_estimator/fusion_odom`, `rt/odommodestate`)
     - **`FAST_LIO`** & **`point_lio_unilidar`** (already present in `/home/unitree/`) and **ROS 2 Foxy**
     - Direct **Unitree SDK2 Python** clients for `g1`, `h2`, and `r1` (`unitree_sdk2py`).
   - Unlike Go2's single physical map slot, PC2 has ample local disk storage, so maps, waypoints, and missions should be stored **on the robot** (`/home/unitree/unitree_maps/`) as the single source of truth—allowing both the **Web UI** and the **On-Robot Voice Controller** to share maps, waypoints, and missions identically.

---

## 2. Phase 1 — Multi-Robot Abstraction Layer (G1, H2, H2-X, R1)

Refactor hardcoded G1 modules into a unified `robots/` driver package so telemetry, remote control, navigation, and voice commands work across all four humanoids without branching logic scattered in `dashboard_3d.py`.

### 2.1 Proposed Package Layout

```text
robots/
  __init__.py          # Registry & auto-detection (rt/api/robot_type_service or --robot flag)
  base.py              # BaseRobotProfile + BaseRobotController ABC
  g1.py                # Unitree G1 (29-DOF, LocoClient, G1ArmActionClient, AudioClient)
  h2.py                # Unitree H2 (31-DOF, h2.loco.LocoClient, transition-table guard)
  h2x.py               # Unitree H2-X (H2 locomotion base + extended upper-body/hand DOF map)
  r1.py                # Unitree R1 (24/22/20-DOF, r1.loco.LocoClient, unreported-FSM tracker)
  h1.py                # Legacy H1 read-only thermal/pose support
```

### 2.2 Per-Robot Control & Telemetry Matrix

| Capability | G1 | H2 | H2-X | R1 |
|---|---|---|---|---|
| **LowState IDL** | `unitree_hg::LowState_` (29 DOF) | `unitree_hg::LowState_` (31 DOF) | `unitree_hg::LowState_` (configurable DOF) | `unitree_hg::LowState_` (22/24 DOF) |
| **Loco SDK Client** | `g1.loco.LocoClient` | `h2.loco.LocoClient` | `h2.loco.LocoClient` | `r1.loco.LocoClient` |
| **Walk / Active FSM** | `500` (Walk) / `801` (Run) | `601` (HybridWalk) / `703` (PhaseWalk) / `701` (WalkNew) | Same as H2 (configurable override) | `811` / `830` (AmpMotion) |
| **Lock / Ready Stand** | `4` (LockStand) | `4` (FixStand) | `4` (FixStand) | `4` (Stance / Lock) |
| **Get Up FSM** | `702` (Lie2Stand) / `706` (Squat2Stand) | `802` (GetUp) | `802` (GetUp) | `701` (Qishen — face-up & face-down) |
| **Lie Down FSM** | Controlled `Sit (3)` / `Squat (2)` → `Damp (1)` | `803` (LieDown) | `803` (LieDown) | `702` (Tangxia) |
| **Soft E-Stop** | `1` (Damp) + `StopMove()` | `1` (Passive/Damp) + `StopMove()` | `1` (Passive/Damp) + `StopMove()` | `1` (Damping) + `StopMove()` |
| **Wave / Hello** | `G1ArmActionClient(26)` / `WaveHand()` | `rt/api/arm/request` `#26` (in `PhaseWalk` 703) | `rt/api/arm/request` `#26` | `r1.LocoClient.WaveHand()` / `rt/api/arm/request` |
| **Velocity Drive** | `SetVelocity(vx, vy, omega, dur)` | `SetVelocity(vx, vy, omega, dur)` | `SetVelocity(vx, vy, omega, dur)` | `SetVelocity(7105)` (sticks zeroed) |
| **Nav Footprint Radius** | `0.35 m` | `0.45 m` | `0.48 m` | `0.32 m` |
| **Safe Nav Speed Caps** | `vx ≤ 0.6, vy ≤ 0.2, ω ≤ 0.6` | `vx ≤ 0.5, vy ≤ 0.15, ω ≤ 0.5` | `vx ≤ 0.5, vy ≤ 0.15, ω ≤ 0.5` | `vx ≤ 0.7, vy ≤ 0.25, ω ≤ 0.7` |

### 2.3 Unified `BaseRobotController` Interface

Every robot controller implements a single, safe contract consumed by the Web UI, Waypoint Navigator, and Voice Executor:

- `get_status() -> dict` (FSM ID, human name, battery, motion mode, transition allow-list)
- `set_velocity(vx: float, vy: float, omega: float, duration: float = 0.5) -> bool`
- `stop_move() -> None` (zero velocity immediately)
- `emergency_damp() -> None` (stop teleop + stop nav + `Damp()`)
- `ensure_walk_ready() -> Tuple[bool, str]` (verifies robot is in a walking-capable FSM; refuses unsafe automatic stand-up from Zero Torque)
- `stand_up() -> Tuple[bool, str]`
- `lie_down() -> Tuple[bool, str]`
- `wave_hello() -> Tuple[bool, str]`
- `get_odom() -> Optional[Pose2D]` (from `rt/state_estimator/fusion_odom` / `rt/odommodestate`)

---

## 3. Phase 2 — SLAM, Mapping & Localization Stack (`nav/`)

### 3.1 System Dataflow

```text
[Livox MID-360 / Unitree L2] ──► [LiDAR Driver] ──► [FAST-LIO2 Mapping] ──► map.pcd + map.pgm + map.yaml
                                      │                                              │
                                      ▼                                              ▼
                       [FAST-LIO-Localization / ICP] ◄── Initial Pose (x,y,yaw) ◄── [Map Store]
                                      │
                                      ▼ (20 Hz Pose2D in map frame)
[RealSense D435i Depth] ──► [Local Obstacle Grid] ──► [Global A* + Local DWA/RPP] ──► LocoClient.SetVelocity()
                                                                 ▲
                                                                 │
                                        [Mission Runner: Run / Pause / Continue / Repeat]
                                               ▲                           ▲
                                        [Web UI / SocketIO]       [On-Robot Voice Engine]
```

### 3.2 Pluggable SLAM Backends (`nav/slam_backend.py`)

1. **Primary Backend — `FastLioNavBackend` (Works on G1, H2, H2-X, R1)**:
   - **Mapping Mode**:
     - Launches LiDAR driver (`livox_ros_driver2` for Livox MID-360 on G1/H2, or `unitree_lidar_ros2` for Unitree L2 on R1/H2-X) + `FAST_LIO` (or `point_lio_unilidar`) as managed child processes.
     - Streams downsampled world point cloud (`0.10 m` voxel grid) and live odometry to the Web UI at `5 Hz` via SocketIO / binary WebSocket.
     - On **Stop & Save**, writes full `map.pcd` and automatically generates a 2D occupancy grid (`map.pgm` + `map.yaml`, `0.05 m/pixel`) by slicing the 3D cloud within the robot's obstacle height band (`z ∈ [0.15 m, 1.85 m]` relative to local ground estimate) and applying morphological noise filtering.
   - **Localization Mode**:
     - Loads `map.pcd` into a KD-Tree / NDT / GICP matcher (`open3d` or `FAST_LIO_LOCALIZATION` ROS 2 node).
     - User drags initial pose `(x, y, yaw)` on the 3D map (matching `unitree_ui`'s UX) or uses the last saved pose; ICP aligns the live scan against `map.pcd` and verifies fitness score (`inlier_rmse < 0.15 m`, `fitness > 0.65`) before unlocking Navigation.
     - Publishes fused `map -> base_link` pose at `20 Hz` by combining high-rate FAST-LIO/robot odometry with periodic `2–5 Hz` scan-to-map correction (eliminating drift).
2. **Optional Adapter — `UnitreeNativeSlamBackend`**:
   - Probes `rt/api/slam_operate/request` or `rt/uslam/client_command` so robots with Unitree's factory SLAM module enabled can optionally delegate mapping/localization natively while reusing the exact same Mission Runner and UI.

### 3.3 On-Robot Map, Waypoint & Mission Storage (`nav/map_store.py`)

Directory layout under `/home/unitree/unitree_maps/<map_id>/`:

```text
/home/unitree/unitree_maps/
  index.json                   # [{id, name, robot_type, created_at, active}]
  <map_id>/
    metadata.json              # {id, name, robot_type, resolution, origin, created_at}
    map.pcd                    # 3D point cloud (downsampled display + localization cloud)
    map.pgm                    # 2D occupancy grid (0=occupied, 205=unknown, 254=free)
    map.yaml                   # Standard ROS map_server metadata (resolution, origin, thresholds)
    waypoints.json             # Ordered/named waypoints
    missions.json              # Named missions (sequences of waypoints + repeat config)
```

- **Waypoint Schema**:
  ```json
  {
    "id": "wp_1",
    "index": 1,
    "name": "Charging Dock",
    "x": 1.42,
    "y": -0.35,
    "yaw": 0.0,
    "xy_tolerance": 0.20,
    "yaw_tolerance": 0.18,
    "dwell_sec": 0.0,
    "arrival_action": null
  }
  ```
- **Mission Schema**:
  ```json
  {
    "id": "mission_patrol_1",
    "name": "Lab Patrol",
    "waypoint_ids": ["wp_1", "wp_2", "wp_3"],
    "repeat": true,
    "repeat_count": -1,
    "ping_pong": false,
    "max_linear_speed": 0.45,
    "obstacle_avoidance": true
  }
  ```
- Supports `.zip` export & import (`metadata.json`, `map.pcd`, `map.pgm`, `map.txt`, `waypoints.json`, `missions.json`) for moving maps between robots.

---

## 4. Phase 3 — Waypoint Following, Mission State Machine & Obstacle Avoidance

### 4.1 Global Path Planning (`nav/global_planner.py`)

- Inflates occupied cells in `map.pgm` by `robot_footprint_radius + safety_margin` (e.g., `0.35 m + 0.10 m` for G1).
- Runs **A\* with line-of-sight smoothing (Theta\* / string-pulling)** from current `(x, y)` to target waypoint `(x_g, y_g)` to produce clean, minimal-turn waypoints suited for bipedal walking.
- Automatically re-plans globally if the local obstacle layer blocks the corridor for > `2.0 s`.

### 4.2 Real-Time Obstacle Avoidance (`nav/obstacle_avoidance.py`)

Runs at **15–20 Hz** during every autonomous movement (missions, single-waypoint go-to, and voice step commands):

1. **Multi-Sensor Local Costmap (6 m × 6 m rolling window, 0.05 m cells)**:
   - **LiDAR Layer**: Projects live Livox MID-360 / L2 points in `z ∈ [0.15 m, 1.85 m]` (after tilt compensation from robot IMU) into the local grid.
   - **Depth Camera Layer (Optional / G1 D435i)**: Projects downsampled front depth points (`0.35 m–3.5 m`) to catch thin table legs, glass walls, and low hazards below the head LiDAR FOV.
2. **Humanoid-Safe Local Planner (Regulated Pure Pursuit + DWA Scoring)**:
   - Samples candidate `(vx, vy, omega)` trajectories over a `1.5 s` lookahead horizon respecting per-robot velocity & acceleration limits.
   - Rejects trajectories intersecting inflated obstacle cells (`r_robot + 0.10 m`).
   - Scores remaining trajectories on: path adherence, heading alignment, forward progress, clearance from obstacles, and smoothness (penalizes rapid yaw/lateral oscillations that destabilize bipeds).
3. **3-Zone Safety Envelope**:
   - **Clear (`> 1.2 m`)**: Full mission cruise speed.
   - **Caution (`0.55 m – 1.2 m`)**: Linear speed scales down proportionally + local steering/detour active.
   - **Critical Stop (`< 0.45 m` in front cone `±45°`)**: Immediate `StopMove()`, state transitions to `WAITING_OBSTACLE`; triggers global replan around dynamic obstacle after `1.5 s`; if still blocked after configurable timeout (`15 s`), pauses mission and emits alert (Web UI toast + Robot TTS `"Path blocked, pausing mission"`).

### 4.3 Mission Runner State Machine (`nav/mission_runner.py`)

```text
                ┌──────────────┐
                │     IDLE     │
                └──────┬───────┘
                       │ run_mission() / goto_waypoint()
                       ▼
                ┌──────────────┐  obstacle < 0.45m   ┌──────────────────┐
                │   RUNNING    │────────────────────►│ WAITING_OBSTACLE │
                └──┬───────▲───┘◄────────────────────┴────────┬─────────┘
                   │       │         path cleared / replanned │ timeout
        pause()    │       │ continue()                       │
        or RC/Voice│       │                                  ▼
                   ▼       │                         ┌──────────────────┐
                ┌──────────┴───┐                     │      PAUSED      │
                │    PAUSED    │◄────────────────────┴──────────────────┘
                └──────┬───────┘
                       │ stop() / estop()
                       ▼
                ┌──────────────┐
                │ IDLE / ESTOP │
                └──────────────┘
```

Required mission operations & exact semantics:

| Operation | Behavior |
|---|---|
| **Place Waypoint** | Accepts explicit `(x, y, yaw, name)` from map UI **or** `use_current_pose=True` (from UI "Drop Here" or voice `"place waypoint"`). Auto-assigns sequential index (`1, 2, 3...`). Persists immediately to `waypoints.json`. |
| **Create / Edit Mission** | Creates/updates ordered `waypoint_ids`, `repeat` flag, `repeat_count` (`-1` = infinite), `dwell_sec`, `max_linear_speed`. |
| **Run Mission** | Verifies localized + walking FSM ready (auto-transitions `LockStand -> Walk` only if enabled & safe). Resets `current_wp_idx = 0`, `lap = 1`, plans path to `waypoint_ids[0]`, starts 20 Hz control loop. |
| **Pause Mission** | Immediately sends `StopMove()`, freezes `current_wp_idx` and `lap`, stops publishing velocity commands so manual RC/voice nudges work safely. |
| **Continue Mission** | Re-checks localization & walk FSM, replans from **current** robot pose to `waypoint_ids[current_wp_idx]`, resumes loop. |
| **Repeat Mission** | Upon reaching last waypoint (+ dwell), increments `lap`. If `repeat=True` and (`repeat_count < 0` or `lap <= repeat_count`), sets `current_wp_idx = 0` (or reverses order if `ping_pong=True`) and continues seamlessly. |
| **Go To Waypoint `X`** | Launches a transient single-waypoint mission targeting waypoint index `X` or name `X` with full obstacle avoidance. |
| **Human Override / E-Stop** | Any non-zero physical RC stick input, UI E-STOP, or Voice `"stop"` immediately sends `StopMove()` and transitions `RUNNING -> PAUSED` (or `ESTOP` on Damp). |

---

## 5. Phase 4 — Web UI & API Integration

### 5.1 REST & SocketIO Endpoints (`dashboard_3d.py` / Blueprint `nav/routes.py`)

- **Mapping**: `POST /api/nav/mapping/start`, `POST /api/nav/mapping/stop`, `POST /api/nav/mapping/save`
- **Maps**: `GET /api/nav/maps`, `POST /api/nav/maps/<id>/load`, `DELETE /api/nav/maps/<id>`, `GET /api/nav/maps/<id>/export`, `POST /api/nav/maps/import`
- **Localization**: `POST /api/nav/localize/start`, `POST /api/nav/localize/initial_pose`, `POST /api/nav/localize/stop`
- **Waypoints**: `GET/POST /api/nav/waypoints`, `POST /api/nav/waypoints/drop_here`, `PUT/DELETE /api/nav/waypoints/<wp_id>`
- **Missions**: `GET/POST /api/nav/missions`, `PUT/DELETE /api/nav/missions/<mission_id>`
- **Execution**: `POST /api/nav/mission/run`, `POST /api/nav/mission/pause`, `POST /api/nav/mission/continue`, `POST /api/nav/mission/stop`, `POST /api/nav/goto_waypoint`
- **SocketIO Events**:
  - `nav_state` (5 Hz): `{mode, localized, pose, map_id, mission_id, state, current_wp_idx, lap, obstacle_state, min_obstacle_dist}`
  - `nav_path`: `[[x, y], ...]` planned global path
  - `nav_obstacles`: compact list of local obstacle points for 3D map overlay
  - `nav_cloud`: downsampled Float32 voxel chunks during mapping & map load

### 5.2 Web UI Navigation Drawer / Mode (`assets/js/nav_panel.js`)

- Adds a top-bar mode switch (`3D Monitor` | `Navigation & Maps`) while keeping E-STOP, battery, max motor temp, and PiP head camera always visible.
- **3-Step Stepper** (inspired by `unitree_ui`):
  1. **Mapping**: Start/Stop/Save Map, Saved Maps list with Load / Export `.zip` / Import `.zip` / Delete.
  2. **Localization**: Click-and-drag robot initial pose arrow on map; live LiDAR scan overlay in bright cyan/white for visual verification; fitness badge.
  3. **Waypoints & Missions**:
     - Click-and-drag on map to place numbered waypoint arrows (`WP 1`, `WP 2`, ...) or click **Drop WP at Robot**.
     - Mission builder: select/reorder waypoints, toggle **Repeat Loop**, set **Max Speed** & **Obstacle Avoidance**.
     - Transport controls: **Run**, **Pause**, **Continue**, **Stop**, plus click any waypoint for one-tap **Go To WP X**.

---

## 6. Verification & Rollout Milestones

| Milestone | Deliverable | Acceptance Test |
|---|---|---|
| **M1 — Multi-Robot Core** | `robots/` profiles for G1, H2, H2-X, R1 | Unit tests for FSM guard tables; live G1 telemetry + remote control regression passes |
| **M2 — Mapping & Storage** | LiDAR + FAST-LIO2 mapping, `.pcd`/`.pgm` export, UI 3D map render | Walk G1 around room, save map, reload after service restart, export/import `.zip` |
| **M3 — Localization** | Initial pose setting + 20 Hz map-frame pose tracking | Drag initial pose on saved map; live LiDAR scan aligns cleanly with walls as G1 walks |
| **M4 — Waypoints & Missions** | Waypoint CRUD, Mission Runner (Run/Pause/Continue/Repeat) | Execute 3-WP loop mission on G1: pause mid-leg, continue, verify 2+ repeat laps |
| **M5 — Obstacle Avoidance** | LiDAR + D435i local costmap + DWA/RPP + safety bubble | Step in front of G1 during mission: robot stops `<0.45 m`, detours around static box, resumes to WP |
