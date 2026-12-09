"""
Automated unit & integration test suite for Unitree Web Controller:
  - Multi-robot profiles & FSM guards (G1, H2, H2-X, R1, H1)
  - On-robot offline voice command parser (all 13 commands + safety) & sherpa-onnx ASR
  - MapStore (.pcd, .pgm, .yaml, waypoints, missions, .zip export/import)
  - Global A* + smoothing planner & Local DWA/3-zone obstacle avoidance
  - MissionRunner lifecycle (run, pause, continue, repeat, obstacle wait, voice stop)
  - Flask REST API endpoints
"""

import math
import time
import wave
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import pytest

from nav.global_planner import plan_global_path
from nav.lidar_bridge import LidarBridge
from nav.map_store import MapStore, build_occupancy_grid_from_cloud
from nav.mission_runner import MissionRunner
from nav.obstacle_avoidance import LocalObstacleAvoider
from nav.routes import create_controller_blueprint
from nav.slam_backend import SlamBackend
from robots import create_robot_controller, get_robot_profile, normalize_robot_key
from robots.base import BaseRobotController, Pose2D
from robots.g1 import G1_PROFILE
from robots.h2 import H2_PROFILE, H2RobotController
from robots.r1 import R1RobotController
from voice.asr_engine import OfflineASREngine
from voice.command_parser import contains_stop_keyword, parse_voice_command
from voice.voice_manager import OnboardVoiceManager


class MockRobotController(BaseRobotController):
    """In-memory mock robot controller for safe deterministic testing."""

    def __init__(self, profile=G1_PROFILE, fsm_id: int = 500):
        super().__init__(profile)
        self.fsm_id = fsm_id
        self.velocities: List[Tuple[float, float, float]] = []
        self.events: List[str] = []
        self.update_simulated_odom(Pose2D(0.0, 0.0, 0.0, time.time(), "mock"))

    def init_dds(self):
        pass

    def start(self):
        pass

    def stop(self):
        pass

    def get_status(self) -> Dict:
        return {"robot_type": self.profile.robot_type, "fsm_id": self.fsm_id}

    def get_fsm_id(self) -> Optional[int]:
        return self.fsm_id

    def set_velocity(self, vx: float, vy: float, omega: float, duration: float = 0.5):
        vx, vy, omega = self.clamp_velocity(vx, vy, omega)
        self.velocities.append((vx, vy, omega))
        return True, "ok"

    def stop_move(self):
        self.velocities.append((0.0, 0.0, 0.0))
        self.events.append("stop_move")
        return True, "stopped"

    def trigger_estop(self) -> Dict:
        self._notify_manual_override()
        self.fsm_id = 1
        self.events.append("estop")
        return {"ok": True}

    def trigger_command(self, cmd_id: str, transport: str = "sdk") -> Dict:
        self.events.append(f"cmd:{cmd_id}")
        return {"ok": True}

    def ensure_walk_ready(self, auto_enter_walk: bool = False):
        if self.fsm_id in self.profile.walk_fsm_ids:
            return True, "ready"
        if auto_enter_walk:
            self.fsm_id = self.profile.walk_fsm_ids[0]
            return True, "auto walk"
        return False, "not in walk mode"

    def stand_up(self):
        self.fsm_id = self.profile.walk_fsm_ids[0]
        self.events.append("stand_up")
        return True, "Standing up"

    def lie_down(self):
        self.fsm_id = 1
        self.events.append("lie_down")
        return True, "Lying down"

    def wave_hello(self):
        self.events.append("wave_hello")
        return True, "Waving hello"


# =========================================================================
# 1. Multi-Robot Profiles & Controllers
# =========================================================================
def test_multi_robot_profiles():
    assert normalize_robot_key("G1") == "g1"
    assert normalize_robot_key("H2") == "h2"
    assert normalize_robot_key("H2-X") == "h2x"
    assert normalize_robot_key("h2_x") == "h2x"
    assert normalize_robot_key("R1") == "r1"
    assert normalize_robot_key("h1") == "h1"

    for key, expected_type in [("g1", "G1"), ("h2", "H2"), ("h2x", "H2-X"), ("r1", "R1"), ("h1", "H1")]:
        prof = get_robot_profile(key)
        assert prof.robot_type == expected_type
        assert prof.dof_count > 0
        assert len(prof.motor_names) == prof.dof_count

    # H2 transition table guard
    h2_ctrl = H2RobotController(H2_PROFILE)
    h2_ctrl._cached_fsm = 601  # HybridWalk
    assert h2_ctrl.can_transition(1) is True    # Damp always allowed
    assert h2_ctrl.can_transition(803) is True  # LieDown allowed
    assert h2_ctrl.can_transition(0) is False   # ZeroTorque blocked from Walk

    # R1 controller creation
    r1_ctrl = create_robot_controller("r1")
    assert isinstance(r1_ctrl, R1RobotController)
    assert r1_ctrl.profile.walk_fsm_ids[0] == 811


def test_g1_mc_8_6_0_0_rc_mappings():
    from g1_remote_control import G1_FSM_NAMES, G1_RC_COMMANDS

    assert G1_FSM_NAMES[802] == "Running Mode"
    assert G1_FSM_NAMES[812] == "Climb Mode"
    assert G1_RC_COMMANDS["sit"]["keys"] == ["L2", "LEFT"]
    assert G1_RC_COMMANDS["sit"]["mode"] == "long_2s"
    assert G1_RC_COMMANDS["running_mode"]["keys"] == ["R2", "A"]
    assert G1_RC_COMMANDS["running_mode"]["mode"] == "long_2s"
    assert G1_RC_COMMANDS["regular_mode"]["keys"] == ["R1", "X"]
    assert G1_RC_COMMANDS["regular_mode"]["mode"] == "long_2s"
    assert G1_RC_COMMANDS["waist_3dof"]["keys"] == ["R1", "Y"]
    assert G1_RC_COMMANDS["waist_3dof"]["mode"] == "long_2s"
    assert G1_RC_COMMANDS["climb_mode"]["keys"] == ["R2", "B"]
    assert G1_RC_COMMANDS["climb_mode"]["mode"] == "long_2s"
    assert G1_RC_COMMANDS["walk_stand_toggle"]["mode"] == "double_click"
    assert G1_RC_COMMANDS["adapt_rise"]["keys"] == ["R1", "R2", "X"]
    assert G1_RC_COMMANDS["voice_mode_switch"]["keys"] == ["R1", "R2", "Y"]
    assert G1_RC_COMMANDS["dance_mode"]["keys"] == ["R1", "B"]
    assert G1_RC_COMMANDS["dance_mode"]["mode"] == "long_2s"
    assert G1_RC_COMMANDS["dance_twist"]["keys"] == ["R2", "LEFT"]
    assert G1_RC_COMMANDS["dance_hiphop"]["keys"] == ["L1", "DOWN"]


# =========================================================================
# 2. Voice Command Parser (All 13 Commands + Variations + Safety)
# =========================================================================
@pytest.mark.parametrize(
    "text,expected_action,expected_params",
    [
        ("stop", "stop", {}),
        ("emergency stop", "stop", {}),
        ("Hey Unitree stop right now", "stop", {}),
        ("move forward 3 steps", "move_forward", {"steps": 3}),
        ("walk forward two steps", "move_forward", {"steps": 2}),
        ("step forward", "move_forward", {"steps": 1}),
        ("move forward 25 steps", "move_forward", {"steps": 10}),  # safety clamp
        ("turn right", "turn_right", {"angle_deg": 90.0}),
        ("turn right 45 degrees", "turn_right", {"angle_deg": 45.0}),
        ("turn left", "turn_left", {"angle_deg": 90.0}),
        ("rotate left thirty degrees", "turn_left", {"angle_deg": 30.0}),
        ("move back", "move_back", {"steps": 1}),
        ("move backwards three steps", "move_back", {"steps": 3}),
        ("start mission", "start_mission", {"mission_ref": None}),
        ("run mission patrol", "start_mission", {"mission_ref": "patrol"}),
        ("pause mission", "pause_mission", {}),
        ("continue mission", "continue_mission", {}),
        ("resume mission", "continue_mission", {}),
        ("place waypoint", "place_waypoint", {"name": None}),
        ("drop waypoint kitchen", "place_waypoint", {"name": "kitchen"}),
        ("go to waypoint 2", "goto_waypoint", {"wp_ref": "2"}),
        ("go to paypoint three", "goto_waypoint", {"wp_ref": "3"}),
        ("navigate to way point dock", "goto_waypoint", {"wp_ref": "dock"}),
        ("say hello", "say_hello", {}),
        ("wave", "say_hello", {}),
        ("get up", "get_up", {}),
        ("stand up", "get_up", {}),
        ("lie down", "lie_down", {}),
        ("lay down", "lie_down", {}),
        ("confirm lie down", "confirm", {"target": "lie_down"}),
    ],
)
def test_voice_command_parser_all_13(text, expected_action, expected_params):
    intent = parse_voice_command(text)
    assert intent is not None, f"Failed to parse: {text}"
    assert intent.action == expected_action
    assert intent.params == expected_params
    if expected_action == "stop":
        assert intent.priority == 0
        assert contains_stop_keyword(text)


def test_voice_command_parser_rejects_chatter():
    assert parse_voice_command("the weather is very nice today") is None
    assert parse_voice_command("hey unitree") is None
    assert parse_voice_command("") is None


def test_offline_sherpa_onnx_asr_transcription():
    wav_path = (
        Path(__file__).resolve().parent.parent
        / "models"
        / "voice"
        / "sherpa-onnx-streaming-zipformer-en-20M-2023-02-17"
        / "test_wavs"
        / "0.wav"
    )
    if not wav_path.exists():
        pytest.skip("Offline voice models not downloaded")
    eng = OfflineASREngine()
    assert eng.init_models() is True
    with wave.open(str(wav_path), "rb") as wf:
        pcm = np.frombuffer(wf.readframes(wf.getnframes()), dtype=np.int16).astype(np.float32) / 32768.0
    txt = eng.transcribe_buffer(pcm)
    assert len(txt) > 10


def test_custom_record_your_own_wake_word(tmp_path):
    from voice.wake_word import CustomWakeWordStore, write_wav_16k

    store = CustomWakeWordStore(base_dir=tmp_path)
    # Default wake word MUST be "robot"
    assert store.get_primary_wake_word() == "robot"
    assert store.match_text("robot move forward two steps") == "robot"
    assert store.match_text("hey unitree") is None

    # Create a synthetic modulated speech-like tone burst (0.6s) flanked by silence
    sr = 16000
    t = np.linspace(0, 0.6, int(sr * 0.6), dtype=np.float32)
    sig = 0.25 * (
        np.sin(2 * np.pi * (320 + 280 * t) * t)
        + 0.5 * np.sin(2 * np.pi * (950 - 200 * t) * t)
    )
    padded = np.concatenate([np.zeros(4000, dtype=np.float32), sig, np.zeros(4000, dtype=np.float32)])

    rec = store.enroll_waveform(padded, label="jarvis", asr_transcript="jarvis")
    assert rec["label"] == "jarvis"
    assert store.get_primary_wake_word() == "jarvis"
    assert store.match_text("jarvis turn left") == "jarvis"

    # Acoustic DTW match on slightly noisy version of recorded wake word
    rng = np.random.default_rng(42)
    noisy = sig + rng.normal(0, 0.015, size=sig.shape).astype(np.float32)
    hit, score, lbl = store.match_audio(noisy)
    assert hit is True and score >= 0.66 and lbl == "jarvis"

    # Unrelated white noise should NOT trigger acoustic wake word
    noise = rng.normal(0, 0.2, size=sig.shape).astype(np.float32)
    hit_n, _, _ = store.match_audio(noise)
    assert hit_n is False

    # Persists across reload
    reloaded = CustomWakeWordStore(base_dir=tmp_path)
    assert reloaded.get_primary_wake_word() == "jarvis"
    assert reloaded.get_status()["has_recorded_templates"] is True

    # Reset returns to default "robot"
    reloaded.reset_to_default()
    assert reloaded.get_primary_wake_word() == "robot"
    assert reloaded.get_status()["has_recorded_templates"] is False


# =========================================================================
# 3. MapStore, Global Planner & Obstacle Avoidance
# =========================================================================
def test_map_store_crud_and_zip_roundtrip(tmp_path):
    store = MapStore(base_dir=tmp_path)
    # Build a synthetic room point cloud (wall at x = 4m)
    wall = np.array([[4.0, y, 1.0] for y in np.linspace(-3.0, 3.0, 60)], dtype=np.float32)
    meta = store.save_map("Test Lab", wall, trajectory_xy=[(0.0, 0.0), (1.0, 0.0)], robot_type="G1")
    mid = meta["id"]
    assert len(store.list_maps()) == 1

    wp1 = store.add_waypoint(mid, 1.0, 0.0, 0.0, name="Alpha")
    wp2 = store.add_waypoint(mid, 2.0, 1.0, 1.57, name="Beta")
    assert store.find_waypoint(mid, "1")["id"] == wp1["id"]
    assert store.find_waypoint(mid, "beta")["id"] == wp2["id"]

    mission = store.save_mission(mid, "Loop 1", [wp1["id"], wp2["id"]], repeat=True)
    assert store.find_mission(mid, "loop 1")["id"] == mission["id"]

    # Export & import .zip
    blob = store.export_map_zip(mid)
    imported = store.import_map_zip(blob, override_name="Imported Lab")
    assert imported["name"] == "Imported Lab"
    assert len(store.list_waypoints(imported["id"])) == 2
    assert len(store.list_missions(imported["id"])) == 1


def test_global_planner_routes_around_wall():
    # Wall at x = 2.0, y in [-1.5, 1.5], open corridor at y = 2.5
    wall_pts = np.array([[2.0, y, 0.9] for y in np.linspace(-1.5, 1.5, 80)], dtype=np.float32)
    bounds_pts = np.array([[-1.0, -3.5, 0.0], [5.0, 3.5, 0.0]], dtype=np.float32)
    pts = np.vstack([wall_pts, bounds_pts])
    grid, meta = build_occupancy_grid_from_cloud(pts, resolution=0.05)

    path = plan_global_path(grid, meta, (0.0, 0.0), (4.0, 0.0), inflation_radius_m=0.35)
    assert path is not None
    assert len(path) >= 3  # Must detour around the wall, not straight through
    # Ensure path detours above or below y = +-1.5
    max_abs_y = max(abs(p[1]) for p in path)
    assert max_abs_y > 1.5


def test_local_obstacle_avoidance_3_zones():
    lidar = LidarBridge()
    avoider = LocalObstacleAvoider(lidar, G1_PROFILE.nav_limits)
    pose = Pose2D(0.0, 0.0, 0.0)
    path = [(0.0, 0.0), (3.0, 0.0)]

    # 1. Clear
    lidar.clear_injected_scan()
    cmd, reached = avoider.compute_velocity(pose, path, 0.0, max_linear_speed=0.5)
    assert not reached
    assert cmd.zone == "clear"
    assert cmd.vx > 0.25

    # 2. Critical stop (< 0.45m directly ahead)
    lidar.inject_scan(np.array([[0.35, 0.0, 0.8], [0.36, 0.05, 0.8]], dtype=np.float32))
    cmd_blk, _ = avoider.compute_velocity(pose, path, 0.0, max_linear_speed=0.5)
    assert cmd_blk.zone == "blocked"
    assert cmd_blk.vx == 0.0 and cmd_blk.omega == 0.0
    clear, min_d = avoider.sector_clear("front")
    assert not clear and min_d < 0.40

    # 3. Caution zone (0.85m ahead-left -> slows down & steers right, omega < 0)
    lidar.inject_scan(np.array([[0.85, 0.15, 0.8], [0.85, 0.30, 0.8]], dtype=np.float32))
    cmd_caut, _ = avoider.compute_velocity(pose, path, 0.0, max_linear_speed=0.5)
    assert cmd_caut.zone == "caution"
    assert cmd_caut.vx > 0.0
    assert cmd_caut.omega <= 0.0  # steers away from left obstacle


# =========================================================================
# 4. Mission Runner Lifecycle (Run / Pause / Continue / Repeat / Voice)
# =========================================================================
def test_mission_runner_and_voice_e2e(tmp_path):
    robot = MockRobotController(G1_PROFILE, fsm_id=500)
    store = MapStore(base_dir=tmp_path)
    lidar = LidarBridge()
    slam = SlamBackend(robot, store, lidar)
    avoider = LocalObstacleAvoider(lidar, G1_PROFILE.nav_limits)
    runner = MissionRunner(robot, store, slam, avoider)
    voice = OnboardVoiceManager(
        robot=robot,
        mission_runner=runner,
        obstacle_check=avoider.sector_clear,
        enabled=False,
        confirm_lie_down=True,
    )

    # Map & localize
    meta = store.save_map("Demo", np.array([[5.0, 5.0, 1.0]], dtype=np.float32))
    slam.load_map(meta["id"])
    assert slam.set_initial_pose(0.0, 0.0, 0.0)["ok"]

    # Place WP 1 & WP 2 via voice command!
    res1 = voice.handle_text("place waypoint start")
    assert res1["ok"]
    robot.update_simulated_odom(Pose2D(2.0, 0.0, 0.0, time.time(), "mock"))
    res2 = voice.handle_text("place waypoint target")
    assert res2["ok"]
    wps = store.list_waypoints(meta["id"])
    assert len(wps) == 2

    # Create repeating mission
    mission = store.save_mission(meta["id"], "Patrol", [wps[0]["id"], wps[1]["id"]], repeat=True, repeat_count=2)
    robot.update_simulated_odom(Pose2D(0.0, 0.0, 0.0, time.time(), "mock"))

    # Voice: start mission
    assert voice.handle_text("start mission")["ok"]
    assert runner.get_status()["state"] == "RUNNING"

    # Step 1 tick -> drives robot
    runner.step_once()
    assert runner.get_status()["current_wp_index"] == 1  # Already at WP1 (0,0), advanced to WP2 (2,0)!

    # Voice: pause mission -> preserves WP index
    assert voice.handle_text("pause mission")["ok"]
    assert runner.get_status()["state"] == "PAUSED"
    assert runner.get_status()["current_wp_index"] == 1

    # Voice: continue mission -> resumes toward WP2
    assert voice.handle_text("continue mission")["ok"]
    assert runner.get_status()["state"] == "RUNNING"

    # Insert obstacle -> enters WAITING_OBSTACLE
    lidar.inject_scan(np.array([[0.32, 0.0, 0.8]], dtype=np.float32))
    runner.step_once()
    assert runner.get_status()["state"] == "WAITING_OBSTACLE"

    # Clear obstacle & arrive at WP2 -> loops to Lap 2!
    lidar.clear_injected_scan()
    robot.update_simulated_odom(Pose2D(2.0, 0.0, 0.0, time.time(), "mock"))
    runner.step_once()
    assert runner.get_status()["lap"] == 2
    assert runner.get_status()["current_wp_index"] == 0

    # Voice: stop -> pauses mission & stops motion
    assert voice.handle_text("stop")["ok"]
    assert runner.get_status()["state"] == "PAUSED"

    # Voice: go to waypoint 1
    assert voice.handle_text("go to waypoint 1")["ok"]
    assert runner.get_status()["state"] == "RUNNING"

    # Voice: say hello
    assert voice.handle_text("say hello")["ok"]
    assert "wave_hello" in robot.events

    # Voice: lie down requires confirmation first
    r_lie = voice.handle_text("lie down")
    assert r_lie["ok"] and "confirm" in r_lie["message"].lower()
    assert "lie_down" not in robot.events
    r_conf = voice.handle_text("confirm lie down")
    assert r_conf["ok"]
    assert "lie_down" in robot.events

    # Voice: get up
    assert voice.handle_text("get up")["ok"]
    assert "stand_up" in robot.events


# =========================================================================
# 5. Flask REST Blueprint Integration Test
# =========================================================================
def test_flask_nav_and_voice_api(tmp_path):
    from flask import Flask

    robot = MockRobotController(G1_PROFILE, fsm_id=500)
    store = MapStore(base_dir=tmp_path)
    lidar = LidarBridge()
    slam = SlamBackend(robot, store, lidar)
    avoider = LocalObstacleAvoider(lidar, G1_PROFILE.nav_limits)
    runner = MissionRunner(robot, store, slam, avoider)
    voice = OnboardVoiceManager(robot, mission_runner=runner, enabled=False)

    app = Flask(__name__)
    ctx = {
        "robot_profile": G1_PROFILE,
        "robot_controller": robot,
        "map_store": store,
        "slam_backend": slam,
        "mission_runner": runner,
        "voice_manager": voice,
    }
    app.register_blueprint(create_controller_blueprint(lambda: ctx))
    client = app.test_client()

    assert client.get("/api/robot/profile").get_json()["robot_type"] == "G1"
    assert client.post("/api/nav/mapping/start").status_code == 200
    r_stop = client.post("/api/nav/mapping/stop", json={"name": "API Map"})
    assert r_stop.status_code == 200
    assert r_stop.get_json()["saved"] is True

    assert client.post("/api/nav/localize/initial_pose", json={"x": 0, "y": 0, "yaw": 0}).status_code == 200
    r_wp = client.post("/api/nav/waypoints/drop_here", json={"name": "Origin"})
    assert r_wp.status_code == 200
    wp_id = r_wp.get_json()["waypoint"]["id"]

    r_mis = client.post("/api/nav/missions", json={"name": "TestM", "waypoint_ids": [wp_id], "repeat": True})
    assert r_mis.status_code == 200
    assert client.post("/api/nav/mission/run", json={"mission_id": r_mis.get_json()["mission"]["id"]}).status_code == 200
    assert client.post("/api/nav/mission/pause").status_code == 200
    assert client.post("/api/nav/mission/continue").status_code == 200
    assert client.post("/api/nav/mission/stop").status_code == 200

    assert client.get("/api/voice/status").status_code == 200
    assert client.post("/api/voice/test_command", json={"text": "say hello"}).status_code == 200


def test_voice_manager_no_deadlock_under_concurrent_status_and_wake(tmp_path):
    """Regression test: concurrent ASR wake/transcript callbacks and get_status() must never AB-BA deadlock."""
    import threading
    from voice.voice_manager import OnboardVoiceManager

    robot = MockRobotController()
    vm = OnboardVoiceManager(robot=robot, enabled=True, wake_word_enabled=True)
    vm.wake_store.base_dir = tmp_path

    stop_flag = threading.Event()
    errors = []

    def poller():
        try:
            for _ in range(200):
                if stop_flag.is_set():
                    break
                st = vm.get_status()
                assert "asr" in st and "audio" in st
        except Exception as exc:
            errors.append(exc)

    def speaker():
        try:
            for _ in range(100):
                vm.asr._handle_final_utterance("robot")
                vm.asr._handle_final_utterance("robot say hello")
        except Exception as exc:
            errors.append(exc)

    t1 = threading.Thread(target=poller, daemon=True)
    t2 = threading.Thread(target=speaker, daemon=True)
    t1.start()
    t2.start()
    t1.join(timeout=5.0)
    t2.join(timeout=5.0)
    stop_flag.set()
    assert not t1.is_alive(), "Deadlock detected in VoiceManager.get_status()!"
    assert not t2.is_alive(), "Deadlock detected in ASR callback path!"
    assert not errors, f"Concurrency errors: {errors}"


# =====================================================================
# 8. "Follow Me" Perception, Tracking, Control & Voice/API Tests
# =====================================================================

def test_follow_me_voice_commands():
    from voice.command_parser import parse_voice_command

    for phrase in ("robot follow me", "follow me", "start following", "come with me"):
        intent = parse_voice_command(phrase)
        assert intent is not None and intent.action == "follow_me", f"Failed on {phrase}"

    for phrase in ("robot stop following", "stop following", "unfollow", "stay here"):
        intent = parse_voice_command(phrase)
        assert intent is not None and intent.action == "stop_follow", f"Failed on {phrase}"


def test_distance_estimator_lidar_fusion_and_monocular_fallback():
    from follow.distance_estimator import DistanceEstimator
    from follow.person_detector import PersonDetection

    est = DistanceEstimator(hfov_deg=69.0, vfov_deg=42.0)
    # Person centered in 640x480 image -> bearing ~ 0 rad
    det = PersonDetection(x1=260, y1=100, x2=380, y2=440, confidence=0.9, img_width=640, img_height=480)

    # Synthetic LiDAR: person cluster at x=1.20m + background wall at x=4.0m
    person_pts = np.array([[1.20, y, 1.0] for y in np.linspace(-0.12, 0.12, 12)], dtype=np.float32)
    wall_pts = np.array([[4.00, y, 1.0] for y in np.linspace(-0.15, 0.15, 10)], dtype=np.float32)
    scan = np.vstack([person_pts, wall_pts])

    res = est.estimate(det, lidar_points_body=scan)
    assert res.source == "lidar_fusion"
    assert abs(res.distance_m - 1.20) < 0.08
    assert abs(res.bearing_rad) < 0.05

    # Without LiDAR/depth -> monocular fallback
    res_mono = est.estimate(det, lidar_points_body=None, depth_map_m=None)
    assert res_mono.source == "monocular_est"
    assert 0.5 <= res_mono.distance_m <= 6.0


def test_closest_target_tracker_selects_closest_and_handles_loss():
    from follow.distance_estimator import DistanceEstimator
    from follow.person_detector import PersonDetection
    from follow.target_tracker import ClosestTargetTracker

    tracker = ClosestTargetTracker(estimator=DistanceEstimator(), min_acquire_frames=2, search_timeout_sec=2.0)
    # 3 humans: left at 2.8m, center at 1.35m (closest), right at 3.5m
    det_far_left = PersonDetection(x1=40, y1=160, x2=110, y2=340, confidence=0.85, img_width=640, img_height=480)
    det_closest = PersonDetection(x1=270, y1=80, x2=370, y2=450, confidence=0.92, img_width=640, img_height=480)
    det_far_right = PersonDetection(x1=520, y1=180, x2=580, y2=330, confidence=0.80, img_width=640, img_height=480)

    pts = np.vstack([
        np.array([[1.35, y, 1.0] for y in np.linspace(-0.08, 0.08, 10)], dtype=np.float32),
        np.array([[2.80, 1.10 + y, 1.0] for y in np.linspace(-0.08, 0.08, 10)], dtype=np.float32),
        np.array([[3.50, -1.30 + y, 1.0] for y in np.linspace(-0.08, 0.08, 10)], dtype=np.float32),
    ])

    st1, t1 = tracker.update([det_far_left, det_closest, det_far_right], lidar_points_body=pts, now=10.0)
    assert st1 == "acquiring" and t1 is None
    st2, t2 = tracker.update([det_far_left, det_closest, det_far_right], lidar_points_body=pts, now=10.1)
    assert st2 == "tracking" and t2 is not None
    assert abs(t2.distance_m - 1.35) < 0.10
    assert t2.bbox == det_closest.bbox

    # Occlusion -> searching, then lost_paused after timeout
    st3, _ = tracker.update([], lidar_points_body=pts, now=10.5)
    assert st3 == "searching"
    st4, t4 = tracker.update([], lidar_points_body=pts, now=13.0)
    assert st4 == "lost_paused" and t4 is None


def test_follow_controller_standoff_turn_in_place_and_target_masked_obstacles():
    import math
    from follow.follow_controller import FollowMeController
    from follow.target_tracker import TrackedTarget

    robot = MockRobotController()
    fc = FollowMeController(robot=robot, target_distance_m=1.20, deadband_m=0.15, max_speed_mps=0.45, allow_backup=False)

    # 1. Inside 1.2m deadband (1.22m, straight ahead) -> holding, vx=0, omega=0
    t_hold = TrackedTarget((260, 100, 380, 440), 640, 480, 0.9, distance_m=1.22, bearing_rad=0.02, distance_source="lidar_fusion", last_seen_ts=1.0)
    st, vx, vy, om, zone, _ = fc.compute_follow_command("tracking", t_hold, np.zeros((0, 2), dtype=np.float32), dt=0.1)
    assert st == "holding" and vx == 0.0 and om == 0.0

    # 2. Target at 2.2m straight ahead, with target's own LiDAR cluster at 2.2m -> NOT blocked, moves forward
    t_far = TrackedTarget((260, 100, 380, 440), 640, 480, 0.9, distance_m=2.20, bearing_rad=0.0, distance_source="lidar_fusion", last_seen_ts=1.0)
    obs_target_only = np.array([[2.20, 0.0], [2.22, 0.05], [2.18, -0.05]], dtype=np.float32)
    st, vx, vy, om, zone, _ = fc.compute_follow_command("tracking", t_far, obs_target_only, dt=0.1)
    assert st == "following" and vx > 0.0 and zone == "clear"

    # 3. Non-target obstacle directly in front at 0.45m -> blocked, vx=0
    obs_chair = np.array([[0.45, 0.0], [0.46, 0.05]], dtype=np.float32)
    st, vx, vy, om, zone, _ = fc.compute_follow_command("tracking", t_far, obs_chair, dt=0.1)
    assert st == "blocked" and vx == 0.0 and zone == "blocked"

    # 4. Human off to the left (> 35 deg) -> turn in place (vx=0, omega>0)
    fc._last_cmd = (0.0, 0.0, 0.0)
    t_left = TrackedTarget((40, 100, 160, 440), 640, 480, 0.9, distance_m=2.0, bearing_rad=math.radians(42.0), distance_source="lidar_fusion", last_seen_ts=1.0)
    st, vx, vy, om, zone, _ = fc.compute_follow_command("tracking", t_left, np.zeros((0, 2), dtype=np.float32), dt=0.1)
    assert vx == 0.0 and om > 0.0

    # 5. Human too close (0.80m) with allow_backup=False -> holds position (vx=0)
    fc._last_cmd = (0.0, 0.0, 0.0)
    t_close = TrackedTarget((220, 50, 420, 470), 640, 480, 0.9, distance_m=0.80, bearing_rad=0.0, distance_source="lidar_fusion", last_seen_ts=1.0)
    st, vx, vy, om, zone, _ = fc.compute_follow_command("tracking", t_close, np.zeros((0, 2), dtype=np.float32), dt=0.1)
    assert st == "holding" and vx == 0.0


def test_follow_me_voice_and_flask_api():
    import time
    from flask import Flask
    from follow.follow_controller import FollowMeController
    from follow.person_detector import PersonDetection
    from follow.routes import create_follow_blueprint
    from voice.voice_manager import OnboardVoiceManager

    class DummyCam:
        def fetch_frame(self, max_age=0.08):
            return b"\xff\xd8fake\xff\xd9"

    class DummyDetector:
        backend = "dummy"
        error = None
        def init(self):
            return True
        def detect_jpeg(self, b):
            # Person centered at ~2.4m (monocular height ~260px in 480p) -> should drive robot.set_velocity(vx > 0)
            return None, [PersonDetection(270, 110, 370, 370, 0.9, 640, 480)]

    robot = MockRobotController()
    fc = FollowMeController(robot=robot, camera=DummyCam(), detector=DummyDetector(), target_distance_m=1.20)
    vm = OnboardVoiceManager(robot=robot, follow_controller=fc, enabled=True, wake_word_enabled=True)

    # Voice command "robot follow me" starts FollowMeController and drives set_velocity()
    r_start = vm.handle_text("robot follow me")
    assert r_start["ok"] is True
    assert fc.is_running() is True
    time.sleep(0.35)
    st_live = fc.get_status()
    assert st_live["error"] is None, f"Unexpected control loop error: {st_live['error']}"
    assert any(v[0] > 0.0 for v in robot.velocities), f"Expected set_velocity(vx>0), got {robot.velocities}"

    # Priority 0 "stop" immediately stops FollowMeController
    r_stop = vm.handle_text("stop")
    assert r_stop["ok"] is True
    assert fc.is_running() is False

    # Flask REST routes
    app = Flask(__name__)
    app.register_blueprint(create_follow_blueprint(lambda: fc))
    client = app.test_client()

    assert client.get("/api/follow/status").status_code == 200
    r_cfg = client.post("/api/follow/config", json={"target_distance_m": 1.35, "allow_backup": False})
    assert r_cfg.status_code == 200
    assert r_cfg.get_json()["status"]["config"]["target_distance_m"] == 1.35

    r_api_start = client.post("/api/follow/start", json={"target_distance_m": 1.2})
    assert r_api_start.status_code == 200 and r_api_start.get_json()["ok"] is True
    assert fc.is_running() is True

    r_api_stop = client.post("/api/follow/stop")
    assert r_api_stop.status_code == 200 and fc.is_running() is False
