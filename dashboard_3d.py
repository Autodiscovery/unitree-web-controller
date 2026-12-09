import os
# Prevent ARM64 OpenBLAS multi-thread spin deadlock (exec_blas_async_wait) when
# voice MFCC/DTW and LiDAR/SLAM threads run numpy matmul concurrently.
for _blas_env in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ.setdefault(_blas_env, "1")

import sys
import time
import secrets
import logging
import argparse
from threading import Lock, Thread
from flask import Flask, Response, render_template, jsonify, request, send_from_directory
from flask_socketio import SocketIO

from unitree_sdk2py.core.channel import ChannelSubscriber, ChannelFactoryInitialize
from g1_camera_manager import G1CameraManager
from xr_teleop_manager import XRTeleopManager
from robots import (
    SUPPORTED_ROBOTS,
    create_robot_controller,
    get_robot_profile,
    normalize_robot_key,
)
from nav import (
    LidarBridge,
    LocalObstacleAvoider,
    MapStore,
    MissionRunner,
    SlamBackend,
    create_controller_blueprint,
)
from voice import OnboardVoiceManager
from follow import FollowMeController, create_follow_blueprint

# Robot runtime state
ROBOT_PROFILE = None
ROBOT_TYPE = None
MOTOR_NAMES = None
MOTOR_TO_MESH = None
URDF_FILENAME = None
URDF_PATH = None
DEFAULT_PORT = 8081
DEFAULT_HOST = "0.0.0.0"
LowState_ = None

app = Flask(__name__)
app.config['SECRET_KEY'] = os.getenv('FLASK_SECRET_KEY', secrets.token_hex(16))
app.config['TEMPLATES_AUTO_RELOAD'] = True
socketio = SocketIO(app, cors_allowed_origins="*", logger=False, engineio_logger=False)

log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

# Global variable to store latest motor data
motor_data = {
    'temperatures': [],
    'positions': [],
    'timestamp': 0
}
data_lock = Lock()
UPDATE_INTERVAL = 0.05  # Default 20 Hz UI update rate
_subscriber_ref = None
xr_teleop_manager = None
camera_manager = G1CameraManager()
remote_controller = None
map_store = None
lidar_bridge = None
slam_backend = None
obstacle_avoider = None
mission_runner = None
voice_manager = None
follow_controller = None


def _get_ext_context():
    return {
        "robot_profile": ROBOT_PROFILE,
        "robot_controller": remote_controller,
        "map_store": map_store,
        "slam_backend": slam_backend,
        "mission_runner": mission_runner,
        "voice_manager": voice_manager,
        "follow_controller": follow_controller,
    }


app.register_blueprint(create_controller_blueprint(_get_ext_context))
app.register_blueprint(create_follow_blueprint(lambda: follow_controller))


def load_robot_config(robot_type):
    """Load configuration & DDS LowState IDL for G1, H2, H2-X, R1, or H1."""
    global ROBOT_PROFILE, ROBOT_TYPE, MOTOR_NAMES, MOTOR_TO_MESH
    global URDF_FILENAME, URDF_PATH, DEFAULT_PORT, DEFAULT_HOST, LowState_

    profile = get_robot_profile(robot_type)
    ROBOT_PROFILE = profile
    ROBOT_TYPE = profile.robot_type
    MOTOR_NAMES = profile.motor_names
    MOTOR_TO_MESH = profile.motor_to_mesh
    URDF_FILENAME = profile.urdf_filename
    URDF_PATH = profile.urdf_path
    DEFAULT_PORT = profile.default_port
    DEFAULT_HOST = profile.default_host

    if profile.lowstate_family == "hg":
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_ as HG_LowState
        LowState_ = HG_LowState
    else:
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_ as GO_LowState
        LowState_ = GO_LowState


def low_state_callback(msg):
    """Process received LowState data and update dashboard."""
    global motor_data

    if hasattr(msg, 'motor_state') and len(msg.motor_state) > 0:
        temps = []
        positions = []
        max_motors = ROBOT_PROFILE.dof_count if ROBOT_PROFILE is not None else len(MOTOR_NAMES)
        for i, motor in enumerate(msg.motor_state):
            if i >= max_motors:
                continue

            motor_info = {
                'motor_id': i,
                'motor_name': MOTOR_NAMES.get(i, f'Motor {i}'),
                'mesh_name': MOTOR_TO_MESH.get(i, ''),
            }

            if hasattr(motor, 'temperature'):
                temp = motor.temperature
                try:
                    if hasattr(temp, '__len__') and len(temp) >= 2:
                        motor_info['surface'] = int(temp[0])
                        motor_info['winding'] = int(temp[1])
                        motor_info['temp1'] = int(temp[0])
                        motor_info['temp2'] = int(temp[1])
                        motor_info['avg'] = (int(temp[0]) + int(temp[1])) / 2.0
                    elif hasattr(temp, '__len__') and len(temp) == 1:
                        motor_info['surface'] = int(temp[0])
                        motor_info['winding'] = int(temp[0])
                        motor_info['temp1'] = int(temp[0])
                        motor_info['temp2'] = int(temp[0])
                        motor_info['avg'] = int(temp[0])
                    else:
                        motor_info['surface'] = int(temp)
                        motor_info['winding'] = int(temp)
                        motor_info['temp1'] = int(temp)
                        motor_info['temp2'] = int(temp)
                        motor_info['avg'] = int(temp)
                except (TypeError, AttributeError):
                    motor_info['surface'] = int(temp)
                    motor_info['winding'] = int(temp)
                    motor_info['temp1'] = int(temp)
                    motor_info['temp2'] = int(temp)
                    motor_info['avg'] = int(temp)

            if hasattr(motor, 'q'):
                motor_info['position'] = float(motor.q)
                positions.append({
                    'motor_id': i,
                    'position': float(motor.q),
                    'link_name': MOTOR_TO_MESH.get(i, None),
                })

            if hasattr(motor, 'dq'):
                motor_info['velocity'] = float(motor.dq)
            if hasattr(motor, 'tau_est'):
                motor_info['torque'] = float(motor.tau_est)

            temps.append(motor_info)

        payload = {
            'temperatures': temps,
            'positions': positions,
            'timestamp': time.time()
        }
        with data_lock:
            motor_data = payload

        socketio.emit('motor_update', payload)


def _poll_lowstate(subscriber):
    """Poll latest LowState at UPDATE_INTERVAL to avoid deserializing 1000 Hz DDS callbacks in Python."""
    while True:
        msg = subscriber.Read()
        if msg is not None:
            low_state_callback(msg)
        if UPDATE_INTERVAL > 0:
            time.sleep(UPDATE_INTERVAL)


def init_robot_subscriber(network_interface=None):
    """Initialize the robot data subscriber."""
    global _subscriber_ref
    print("Initializing robot connection...")
    print(f"Network interface: {network_interface}")

    domain_id = 0

    try:
        if network_interface:
            print(f"Initializing with domain {domain_id} and interface {network_interface}")
            ChannelFactoryInitialize(domain_id, network_interface)
        else:
            print(f"Initializing with domain {domain_id}")
            ChannelFactoryInitialize(domain_id)
    except Exception as e:
        print(f"Warning during ChannelFactoryInitialize: {e}")

    print("Creating subscriber for topic: rt/lowstate")
    lowstate_subscriber = ChannelSubscriber("rt/lowstate", LowState_)

    print("Initializing subscriber polling thread...")
    lowstate_subscriber.Init()
    _subscriber_ref = lowstate_subscriber
    poll_thread = Thread(target=_poll_lowstate, args=(lowstate_subscriber,), daemon=True)
    poll_thread.start()

    print("Robot subscriber initialized successfully!")
    print("Waiting for messages on rt/lowstate...")


@app.route('/')
def index():
    """Serve the main 3D dashboard page."""
    tpl = ROBOT_PROFILE.template_name if ROBOT_PROFILE is not None else 'index_g1.html'
    return render_template(tpl)


@app.route('/api/motors')
def get_motors():
    with data_lock:
        return jsonify(motor_data)


@app.route('/api/motor_mapping')
def get_motor_mapping():
    return jsonify({
        'motor_names': MOTOR_NAMES,
        'motor_to_mesh': MOTOR_TO_MESH
    })


@app.route('/assets/<path:filename>')
def serve_assets(filename):
    assets_path = os.path.join(os.path.dirname(__file__), 'assets')
    return send_from_directory(assets_path, filename)


@app.route('/api/urdf')
def get_urdf():
    urdf_path = os.path.join(os.path.dirname(__file__), URDF_PATH, URDF_FILENAME)
    try:
        with open(urdf_path, 'r') as f:
            return f.read(), 200, {'Content-Type': 'application/xml'}
    except Exception as e:
        return jsonify({'error': str(e)}), 404


@app.route('/assets/js/<path:filename>')
def serve_js(filename):
    js_path = os.path.join(os.path.dirname(__file__), 'assets', 'js')
    return send_from_directory(js_path, filename)


@app.route('/api/xr_teleop/status')
def xr_teleop_status():
    if xr_teleop_manager is None:
        return jsonify({'error': 'XR Teleoperate is only configured for G1'}), 400
    return jsonify(xr_teleop_manager.get_status())


@app.route('/api/xr_teleop/launch', methods=['POST'])
def xr_teleop_launch():
    if xr_teleop_manager is None:
        return jsonify({'ok': False, 'error': 'XR Teleoperate is only configured for G1'}), 400
    body = request.get_json(silent=True) or {}
    result = xr_teleop_manager.launch(
        input_mode=body.get('input_mode', 'hand'),
        display_mode=body.get('display_mode', 'pass-through'),
        frequency=body.get('frequency', 30.0),
    )
    return jsonify(result), (200 if result.get('ok') else 400)


@app.route('/api/xr_teleop/start_tracking', methods=['POST'])
def xr_teleop_start_tracking():
    if xr_teleop_manager is None:
        return jsonify({'ok': False, 'error': 'XR Teleoperate is only configured for G1'}), 400
    result = xr_teleop_manager.start_tracking()
    return jsonify(result), (200 if result.get('ok') else 400)


@app.route('/api/xr_teleop/stop', methods=['POST'])
def xr_teleop_stop():
    if xr_teleop_manager is None:
        return jsonify({'ok': False, 'error': 'XR Teleoperate is only configured for G1'}), 400
    result = xr_teleop_manager.stop()
    return jsonify(result), (200 if result.get('ok') else 400)


@app.route('/api/camera/stream')
def camera_stream():
    try:
        fps = float(request.args.get('fps', 15))
    except (TypeError, ValueError):
        fps = 15.0
    overlay = (request.args.get('overlay') or '').strip().lower()
    processor = (
        (lambda frame: follow_controller.annotate_jpeg(frame) if follow_controller is not None else frame)
        if overlay == 'follow'
        else None
    )
    return Response(
        camera_manager.stream_generator(target_fps=fps, frame_processor=processor),
        mimetype='multipart/x-mixed-replace; boundary=frame',
        headers={
            'Cache-Control': 'no-store, no-cache, must-revalidate, max-age=0',
            'Pragma': 'no-cache',
            'X-Accel-Buffering': 'no',
        },
    )


@app.route('/api/camera/depth/stream')
def camera_depth_stream():
    return Response(
        camera_manager.depth_stream_generator(),
        mimetype='multipart/x-mixed-replace; boundary=frame',
        headers={
            'Cache-Control': 'no-store, no-cache, must-revalidate, max-age=0',
            'Pragma': 'no-cache',
            'X-Accel-Buffering': 'no',
        },
    )


@app.route('/api/camera/snapshot')
def camera_snapshot():
    frame = camera_manager.fetch_frame(max_age=0.05)
    if frame is None:
        return jsonify({'error': camera_manager.get_info().get('error') or 'Camera frame unavailable'}), 503
    if (request.args.get('overlay') or '').strip().lower() == 'follow' and follow_controller is not None:
        frame = follow_controller.annotate_jpeg(frame)
    headers = {'Cache-Control': 'no-store'}
    if request.args.get('download'):
        headers['Content-Disposition'] = f'attachment; filename="g1_camera_{int(time.time())}.jpg"'
    return Response(frame, mimetype='image/jpeg', headers=headers)


@app.route('/api/camera/info')
def camera_info():
    return jsonify(camera_manager.get_info())


@app.route('/api/remote/status')
def remote_status():
    if remote_controller is None:
        return jsonify({'error': f'Remote control is not configured for {ROBOT_TYPE}'}), 400
    return jsonify(remote_controller.get_status())


@app.route('/api/remote/command', methods=['POST'])
def remote_command():
    if remote_controller is None:
        return jsonify({'ok': False, 'error': f'Remote control is not configured for {ROBOT_TYPE}'}), 400
    body = request.get_json(silent=True) or {}
    cmd_id = body.get('command')
    transport = body.get('transport', 'sdk')
    if not cmd_id:
        return jsonify({'ok': False, 'error': 'Missing command'}), 400
    result = remote_controller.trigger_command(cmd_id, transport=transport)
    return jsonify(result), (200 if result.get('ok') else 400)


@app.route('/api/remote/cancel', methods=['POST'])
def remote_cancel():
    if remote_controller is None:
        return jsonify({'ok': False, 'error': 'Remote control unavailable'}), 400
    remote_controller.cancel_active()
    return jsonify({'ok': True})


@app.route('/api/remote/sticks', methods=['POST'])
def remote_sticks_http():
    """HTTP fallback for virtual dual joysticks (in addition to SocketIO rc_sticks)."""
    if remote_controller is None:
        return jsonify({'ok': False, 'error': 'Remote control unavailable'}), 400
    body = request.get_json(silent=True) or {}
    lx = float(body.get('lx', 0.0))
    ly = float(body.get('ly', 0.0))
    rx = float(body.get('rx', 0.0))
    ry = float(body.get('ry', 0.0))
    if (abs(lx) > 0.05 or abs(ly) > 0.05 or abs(rx) > 0.05 or abs(ry) > 0.05) and follow_controller is not None and follow_controller.is_running():
        follow_controller.stop(reason='manual_rc_override')
    remote_controller.set_sticks(
        lx,
        ly,
        rx,
        ry,
        transport=body.get('transport', 'rc'),
    )
    return jsonify({'ok': True})


@app.route('/api/remote/estop', methods=['POST'])
def remote_estop():
    if remote_controller is None:
        return jsonify({'ok': False, 'error': 'Remote control unavailable'}), 400
    if follow_controller is not None:
        follow_controller.stop(reason='estop')
    if mission_runner is not None:
        mission_runner.stop_mission()
    if voice_manager is not None:
        voice_manager.motion.cancel()
    result = remote_controller.trigger_estop()
    return jsonify(result)


@app.route('/api/mode/dev', methods=['POST'])
def mode_dev():
    if remote_controller is None:
        return jsonify({'ok': False, 'error': 'Remote control unavailable'}), 400
    result = remote_controller.enter_dev_mode()
    return jsonify(result), (200 if result.get('ok') else 400)


@socketio.on('rc_sticks')
def handle_rc_sticks(data):
    if remote_controller is None or not isinstance(data, dict):
        return
    lx = float(data.get('lx', 0.0))
    ly = float(data.get('ly', 0.0))
    rx = float(data.get('rx', 0.0))
    ry = float(data.get('ry', 0.0))
    if (abs(lx) > 0.05 or abs(ly) > 0.05 or abs(rx) > 0.05 or abs(ry) > 0.05) and follow_controller is not None and follow_controller.is_running():
        follow_controller.stop(reason='manual_rc_override')
    remote_controller.set_sticks(
        lx,
        ly,
        rx,
        ry,
        transport=data.get('transport', 'rc'),
    )


@socketio.on('rc_raw')
def handle_rc_raw(data):
    if remote_controller is None or not isinstance(data, dict):
        return
    remote_controller.set_raw_keys(data.get('keys', []))


@socketio.on('connect')
def handle_socketio_connect():
    if xr_teleop_manager is not None:
        socketio.emit('xr_teleop_status', xr_teleop_manager.get_status())
    if remote_controller is not None:
        socketio.emit('remote_status', remote_controller.get_status())
    if mission_runner is not None:
        socketio.emit('nav_state', mission_runner.get_status())
    if voice_manager is not None:
        socketio.emit('voice_status', voice_manager.get_status())
    if follow_controller is not None:
        socketio.emit('follow_status', follow_controller.get_status())


def run_flask_app():
    socketio.run(app, host=DEFAULT_HOST, port=DEFAULT_PORT, debug=False, allow_unsafe_werkzeug=True)


def main():
    global UPDATE_INTERVAL, xr_teleop_manager, remote_controller
    global map_store, lidar_bridge, slam_backend, obstacle_avoider, mission_runner, voice_manager, follow_controller

    parser = argparse.ArgumentParser(description='Unitree Humanoid Web Controller (G1 / H2 / H2-X / R1 / H1)')
    parser.add_argument(
        '--robot', '-r',
        type=str,
        default=os.getenv('UNITREE_ROBOT', 'g1'),
        help=f"Robot type: {', '.join(SUPPORTED_ROBOTS)}, h2-x, or auto (default: g1)",
    )
    parser.add_argument('--interface', '-i', type=str, default=None,
                        help='Network interface (e.g., eth0, enp3s0)')
    parser.add_argument('--rate', type=float, default=20.0,
                        help='Maximum dashboard update rate in Hz (default: 20.0)')
    parser.add_argument('--no-voice', action='store_true',
                        help='Disable on-robot offline voice controller')
    parser.add_argument('--no-nav', action='store_true',
                        help='Disable waypoint navigation & SLAM stack')
    args = parser.parse_args()
    UPDATE_INTERVAL = (1.0 / args.rate) if args.rate > 0 else 0.0

    try:
        robot_key = normalize_robot_key(args.robot)
        load_robot_config(robot_key)
        print(f"Loaded configuration for {ROBOT_PROFILE.display_name} ({ROBOT_TYPE})")
    except Exception as e:
        print(f"Error loading robot configuration: {e}")
        sys.exit(1)

    iface = args.interface or os.getenv('UNITREE_INTERFACE', 'eth0')
    print(f"Using network interface: {iface}")

    if ROBOT_PROFILE.supports_xr_teleop:
        xr_teleop_manager = XRTeleopManager(
            network_interface=iface,
            on_status_change=lambda st: socketio.emit('xr_teleop_status', st),
        )
        print(f"XR Teleoperate manager ready (Quest 3 URL: {xr_teleop_manager.vuer_url})")

    try:
        init_robot_subscriber(iface)
    except Exception as e:
        print(f"Error initializing robot connection: {e}")
        print("Starting dashboard anyway (no live data will be available)")

    remote_controller = create_robot_controller(
        robot_key,
        on_status_change=lambda st: socketio.emit('remote_status', st),
        estop_hook=lambda: xr_teleop_manager.stop() if xr_teleop_manager is not None else None,
    )
    if remote_controller is not None:
        remote_controller.init_dds()
        remote_controller.start()
        print(f"{ROBOT_TYPE} Remote Control ready!")

        if not args.no_nav:
            map_store = MapStore()
            lidar_bridge = LidarBridge(interface=iface)
            slam_backend = SlamBackend(remote_controller, map_store, lidar_bridge)
            obstacle_avoider = LocalObstacleAvoider(lidar_bridge, ROBOT_PROFILE.nav_limits)
            mission_runner = MissionRunner(
                robot=remote_controller,
                map_store=map_store,
                slam=slam_backend,
                avoider=obstacle_avoider,
                on_state_change=lambda st: socketio.emit('nav_state', st),
                on_alert=lambda msg: voice_manager.feedback.speak(msg) if voice_manager else None,
            )
            slam_backend.start()
            mission_runner.start()
            print(f"{ROBOT_TYPE} Waypoint Navigation & SLAM stack ready (maps dir: {map_store.base_dir})")

        follow_controller = FollowMeController(
            robot=remote_controller,
            camera=camera_manager,
            lidar=lidar_bridge,
            avoider=obstacle_avoider,
            mission_runner=mission_runner,
            target_distance_m=1.20,
            on_status_change=lambda st: socketio.emit('follow_status', st),
            on_event=lambda kind, msg: voice_manager.feedback.speak(msg) if voice_manager else None,
        )
        print(f"{ROBOT_TYPE} Follow Me controller ready (target standoff: 1.20 m)")

        if not args.no_voice:
            voice_manager = OnboardVoiceManager(
                robot=remote_controller,
                mission_runner=mission_runner,
                follow_controller=follow_controller,
                obstacle_check=obstacle_avoider.sector_clear if obstacle_avoider else None,
                interface=iface,
                enabled=True,
                wake_word_enabled=True,
                confirm_lie_down=True,
                on_status_change=lambda st: socketio.emit('voice_status', st),
                on_voice_event=lambda ev: socketio.emit('voice_event', ev),
            )
            voice_manager.start()
            print(f"{ROBOT_TYPE} On-Robot Offline Voice Controller ready!")

    print("\n" + "=" * 54)
    print(f"{ROBOT_PROFILE.display_name} Web Controller")
    print("=" * 54)
    print(f"Dashboard available at: http://localhost:{DEFAULT_PORT}")
    print("Press Ctrl+C to exit")
    print("=" * 54 + "\n")

    try:
        run_flask_app()
    except KeyboardInterrupt:
        print("\nShutting down dashboard...")
    finally:
        if follow_controller is not None:
            follow_controller.stop(reason='shutdown')
        if voice_manager is not None:
            voice_manager.stop()
        if mission_runner is not None:
            mission_runner.stop()
        if slam_backend is not None:
            slam_backend.stop()
        if remote_controller is not None:
            remote_controller.stop()


if __name__ == "__main__":
    main()
