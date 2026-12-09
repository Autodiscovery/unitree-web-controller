"""
XR Teleoperate Process & IPC Manager for Unitree G1 (Sports Mode, No Hands).

Manages launching, monitoring, starting tracking, and safely stopping
unitree_robotics_suite/teleop/teleop_hand_and_arm.py with:
  - --arm=G1_29
  - --motion       (Sports mode: keeps G1 RL standing/walking controller active)
  - No --ee flag   (No hands installed: arms-only control)
  - --ipc          (ZMQ IPC control for CMD_START / CMD_STOP & heartbeat)
  - --headless
"""

import atexit
import collections
import os
import re
import signal
import subprocess
import threading
import time
import uuid
from pathlib import Path
from typing import Callable, Dict, Optional

import zmq


VALID_INPUT_MODES = ("hand", "controller")
VALID_DISPLAY_MODES = ("pass-through", "ego", "immersive")

IPC_DATA_ADDR = "ipc://@xr_teleoperate_data.ipc"
IPC_HB_ADDR = "ipc://@xr_teleoperate_hb.ipc"


def _detect_interface_ip(interface: Optional[str], default_ip: str = "192.168.123.164") -> str:
    """Detect IPv4 address for the given Linux network interface."""
    if not interface:
        return default_ip
    try:
        out = subprocess.check_output(
            ["ip", "-4", "-o", "addr", "show", "dev", interface],
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=2.0,
        )
        m = re.search(r"inet\s+(\d+\.\d+\.\d+\.\d+)/", out)
        if m:
            return m.group(1)
    except Exception:
        pass
    return default_ip


class XRTeleopManager:
    """Thread-safe controller for Unitree G1 XR Teleoperate in Sports Mode."""

    def __init__(
        self,
        network_interface: Optional[str] = "eth0",
        quest_ip: str = "192.168.123.217",
        on_status_change: Optional[Callable[[Dict], None]] = None,
    ):
        self.network_interface = network_interface or "eth0"
        self.host_ip = _detect_interface_ip(self.network_interface)
        self.quest_ip = os.getenv("XR_QUEST_IP", quest_ip)
        self.on_status_change = on_status_change

        self.teleop_python = Path(
            os.getenv(
                "XR_TELEOP_PYTHON",
                "/home/unitree/.local/share/mamba/envs/unitree_teleop/bin/python",
            )
        )
        self.libgomp_path = Path(
            os.getenv(
                "XR_TELEOP_LIBGOMP",
                "/home/unitree/.local/share/mamba/envs/unitree_teleop/lib/libgomp.so.1",
            )
        )
        self.repo_dir = Path(
            os.getenv("XR_TELEOP_REPO", "/home/unitree/unitree_robotics_suite")
        )
        self.teleop_dir = self.repo_dir / "teleop"
        self.teleop_script = self.teleop_dir / "teleop_hand_and_arm.py"
        self.cert_path = Path(
            os.getenv("XR_TELEOP_CERT", str(Path.home() / ".config/xr_teleoperate/cert.pem"))
        )
        self.key_path = Path(
            os.getenv("XR_TELEOP_KEY", str(Path.home() / ".config/xr_teleoperate/key.pem"))
        )

        self._lock = threading.RLock()
        self._proc: Optional[subprocess.Popen] = None
        self._stopping = False
        self._input_mode = "hand"
        self._display_mode = "pass-through"
        self._frequency = 30.0
        self._last_error: Optional[str] = None
        self._exit_code: Optional[int] = None
        self._started_at: Optional[float] = None
        self._logs = collections.deque(maxlen=120)

        # IPC heartbeat state
        self._ipc_online = False
        self._ipc_state: Dict = {}
        self._hb_last_ts = 0.0
        self._monitor_stop = threading.Event()
        self._monitor_thread: Optional[threading.Thread] = None
        self._log_thread: Optional[threading.Thread] = None
        self._zmq_ctx = zmq.Context.instance()

        atexit.register(self.shutdown)

    @property
    def vuer_url(self) -> str:
        return f"https://{self.host_ip}:8012?ws=wss://{self.host_ip}:8012"

    def _compute_state_locked(self) -> str:
        running = self._proc is not None and self._proc.poll() is None
        if not running:
            if self._last_error:
                return "error"
            return "stopped"
        if self._stopping:
            return "stopping"
        if self._ipc_online:
            if self._ipc_state.get("STOP"):
                return "stopping"
            if self._ipc_state.get("START"):
                return "tracking"
            if self._ipc_state.get("READY"):
                return "ready"
        return "starting"

    def get_status(self) -> Dict:
        with self._lock:
            running = self._proc is not None and self._proc.poll() is None
            pid = self._proc.pid if running and self._proc is not None else None
            state = self._compute_state_locked()
            return {
                "state": state,
                "running": running,
                "pid": pid,
                "mode": "sports",
                "arm": "G1_29",
                "hands": "none",
                "input_mode": self._input_mode,
                "display_mode": self._display_mode,
                "frequency": self._frequency,
                "ipc_online": self._ipc_online if running else False,
                "ipc_state": dict(self._ipc_state) if running else {},
                "host_ip": self.host_ip,
                "quest_ip": self.quest_ip,
                "interface": self.network_interface,
                "vuer_url": self.vuer_url,
                "started_at": self._started_at,
                "exit_code": self._exit_code,
                "last_error": self._last_error,
                "logs": list(self._logs)[-30:],
            }

    def _emit_status(self):
        if self.on_status_change is not None:
            try:
                self.on_status_change(self.get_status())
            except Exception:
                pass

    def _append_log(self, line: str):
        clean = line.rstrip("\r\n")
        if not clean:
            return
        with self._lock:
            self._logs.append(clean)

    def _validate_environment(self) -> Optional[str]:
        if not self.teleop_python.exists():
            return f"Teleop Python not found: {self.teleop_python}"
        if not self.teleop_script.exists():
            return f"Teleop script not found: {self.teleop_script}"
        if not self.cert_path.exists() or not self.key_path.exists():
            return f"SSL certs not found in {self.cert_path.parent}"
        return None

    def launch(
        self,
        input_mode: str = "hand",
        display_mode: str = "pass-through",
        frequency: float = 30.0,
    ) -> Dict:
        if input_mode not in VALID_INPUT_MODES:
            return {"ok": False, "error": f"Invalid input_mode '{input_mode}'. Must be one of {VALID_INPUT_MODES}."}
        if display_mode not in VALID_DISPLAY_MODES:
            return {"ok": False, "error": f"Invalid display_mode '{display_mode}'. Must be one of {VALID_DISPLAY_MODES}."}

        env_err = self._validate_environment()
        if env_err:
            with self._lock:
                self._last_error = env_err
            self._emit_status()
            return {"ok": False, "error": env_err}

        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                return {"ok": False, "error": "XR Teleoperate is already running.", "status": self.get_status()}

            # Refresh host IP in case interface address changed
            self.host_ip = _detect_interface_ip(self.network_interface, self.host_ip)

            self._input_mode = input_mode
            self._display_mode = display_mode
            self._frequency = float(frequency)
            self._stopping = False
            self._last_error = None
            self._exit_code = None
            self._ipc_online = False
            self._ipc_state = {}
            self._hb_last_ts = 0.0
            self._logs.clear()

            # Build command: ALWAYS Sports Mode (--motion), G1_29, NO hands (no --ee)
            cmd = [
                str(self.teleop_python),
                str(self.teleop_script),
                "--arm=G1_29",
                "--motion",
                "--headless",
                "--ipc",
                f"--network-interface={self.network_interface}",
                f"--img-server-ip={self.host_ip}",
                f"--input-mode={self._input_mode}",
                f"--display-mode={self._display_mode}",
                f"--frequency={self._frequency}",
            ]

            env = os.environ.copy()
            env["PYTHONUNBUFFERED"] = "1"
            env["XR_TELEOP_CERT"] = str(self.cert_path)
            env["XR_TELEOP_KEY"] = str(self.key_path)
            if self.libgomp_path.exists():
                existing_preload = env.get("LD_PRELOAD", "")
                if str(self.libgomp_path) not in existing_preload:
                    env["LD_PRELOAD"] = (
                        f"{self.libgomp_path}:{existing_preload}"
                        if existing_preload
                        else str(self.libgomp_path)
                    )

            self._append_log(
                f"[Launcher] Starting G1 XR Teleop (Sports Mode, No Hands): "
                f"input={self._input_mode}, display={self._display_mode}, iface={self.network_interface}"
            )
            self._append_log(f"[Launcher] Quest 3 URL: {self.vuer_url}")

            try:
                self._proc = subprocess.Popen(
                    cmd,
                    cwd=str(self.teleop_dir),
                    env=env,
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    start_new_session=True,
                )
            except Exception as e:
                self._last_error = f"Failed to launch teleop: {e}"
                self._append_log(f"[Launcher] ERROR: {self._last_error}")
                self._proc = None
                self._emit_status()
                return {"ok": False, "error": self._last_error}

            self._started_at = time.time()
            self._monitor_stop.clear()

            proc = self._proc
            self._log_thread = threading.Thread(
                target=self._read_logs_loop, args=(proc,), daemon=True
            )
            self._log_thread.start()

            self._monitor_thread = threading.Thread(
                target=self._monitor_loop, args=(proc,), daemon=True
            )
            self._monitor_thread.start()

        self._emit_status()
        return {"ok": True, "status": self.get_status()}

    def _read_logs_loop(self, proc: subprocess.Popen):
        try:
            if proc.stdout is not None:
                for line in proc.stdout:
                    self._append_log(line)
        except Exception:
            pass

    def _monitor_loop(self, proc: subprocess.Popen):
        """Subscribe to teleop IPC heartbeat and watch subprocess exit."""
        sub = self._zmq_ctx.socket(zmq.SUB)
        sub.setsockopt(zmq.RCVHWM, 1)
        sub.setsockopt(zmq.LINGER, 0)
        sub.setsockopt_string(zmq.SUBSCRIBE, "")
        sub.connect(IPC_HB_ADDR)

        poller = zmq.Poller()
        poller.register(sub, zmq.POLLIN)

        last_state = None
        last_emit = 0.0

        try:
            while not self._monitor_stop.is_set():
                ret = proc.poll()
                if ret is not None:
                    with self._lock:
                        self._exit_code = ret
                        self._ipc_online = False
                        self._ipc_state = {}
                        was_stopping = self._stopping
                        self._stopping = False
                        if ret != 0 and not was_stopping:
                            self._last_error = f"XR Teleoperate exited unexpectedly (code {ret})"
                            self._append_log(f"[Launcher] {self._last_error}")
                        else:
                            self._append_log(f"[Launcher] XR Teleoperate exited cleanly (code {ret}).")
                        if self._proc is proc:
                            self._proc = None
                    self._emit_status()
                    break

                socks = dict(poller.poll(200))
                now = time.monotonic()
                if sub in socks:
                    # Drain to latest heartbeat message
                    latest = None
                    while True:
                        try:
                            latest = sub.recv_json(flags=zmq.NOBLOCK)
                        except zmq.Again:
                            break
                        except Exception:
                            break
                    if latest is not None:
                        with self._lock:
                            self._ipc_state = latest
                            self._hb_last_ts = now
                            self._ipc_online = True
                else:
                    with self._lock:
                        if self._ipc_online and (now - self._hb_last_ts) > 1.5:
                            self._ipc_online = False
                            self._ipc_state = {}

                cur_state = self.get_status()["state"]
                if cur_state != last_state or (now - last_emit) >= 1.0:
                    last_state = cur_state
                    last_emit = now
                    self._emit_status()
        finally:
            try:
                sub.close(linger=0)
            except Exception:
                pass

    def _send_ipc_cmd(self, cmd: str, timeout_ms: int = 1500) -> Dict:
        reqid = str(uuid.uuid4())
        req = self._zmq_ctx.socket(zmq.REQ)
        req.setsockopt(zmq.LINGER, 0)
        try:
            req.connect(IPC_DATA_ADDR)
            req.send_json({"reqid": reqid, "cmd": cmd})
            if req.poll(timeout_ms):
                reply = req.recv_json()
                return reply
            return {"repid": reqid, "status": "error", "msg": "timeout waiting for teleop IPC reply"}
        except Exception as e:
            return {"repid": reqid, "status": "error", "msg": str(e)}
        finally:
            try:
                req.close(linger=0)
            except Exception:
                pass

    def start_tracking(self) -> Dict:
        """Send CMD_START ('r') over IPC to begin syncing robot arms with Quest 3."""
        with self._lock:
            running = self._proc is not None and self._proc.poll() is None
            if not running:
                return {"ok": False, "error": "XR Teleoperate is not running."}
            if not self._ipc_online:
                return {"ok": False, "error": "XR Teleoperate is still initializing (IPC not ready yet)."}
            if not self._ipc_state.get("READY"):
                return {"ok": False, "error": "XR Teleoperate is not READY yet."}
            if self._ipc_state.get("START"):
                return {"ok": True, "message": "Tracking is already active.", "status": self.get_status()}

        reply = self._send_ipc_cmd("CMD_START")
        if reply.get("status") != "ok":
            return {"ok": False, "error": reply.get("msg", "Failed to send CMD_START"), "status": self.get_status()}

        self._append_log("[Launcher] Sent CMD_START (r) — arm tracking active.")
        self._emit_status()
        return {"ok": True, "status": self.get_status()}

    def stop(self) -> Dict:
        """Gracefully stop XR Teleoperate so G1 arms smoothly return home and release arm_sdk weight."""
        with self._lock:
            proc = self._proc
            if proc is None or proc.poll() is not None:
                self._proc = None
                self._stopping = False
                self._emit_status()
                return {"ok": True, "message": "XR Teleoperate is already stopped.", "status": self.get_status()}
            self._stopping = True
            ipc_online = self._ipc_online

        self._append_log("[Launcher] Stopping XR Teleoperate (returning arms to home position)...")
        self._emit_status()

        sent_graceful = False
        if ipc_online:
            reply = self._send_ipc_cmd("CMD_STOP")
            if reply.get("status") == "ok":
                sent_graceful = True
                self._append_log("[Launcher] Sent CMD_STOP (q) via IPC.")

        if not sent_graceful:
            try:
                proc.send_signal(signal.SIGINT)
                self._append_log("[Launcher] Sent SIGINT for graceful arm homing and exit.")
            except Exception:
                pass

        # Wait in background thread for graceful arm homing & exit (up to 15s) before escalating
        threading.Thread(target=self._wait_and_cleanup, args=(proc,), daemon=True).start()
        return {"ok": True, "status": self.get_status()}

    def _wait_and_cleanup(self, proc: subprocess.Popen):
        try:
            proc.wait(timeout=15.0)
            return
        except subprocess.TimeoutExpired:
            self._append_log("[Launcher] Graceful stop timed out after 15s; sending SIGTERM...")
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except Exception:
                try:
                    proc.terminate()
                except Exception:
                    pass
        try:
            proc.wait(timeout=5.0)
            return
        except subprocess.TimeoutExpired:
            self._append_log("[Launcher] Process unresponsive; sending SIGKILL.")
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def shutdown(self):
        """Called on dashboard exit to ensure teleop cleanly stops."""
        with self._lock:
            proc = self._proc
        if proc is not None and proc.poll() is None:
            self.stop()
            try:
                proc.wait(timeout=10.0)
            except Exception:
                pass
        self._monitor_stop.set()
