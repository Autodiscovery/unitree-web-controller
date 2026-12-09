import sys
import time
import os
import secrets
import logging
import argparse
from threading import Lock, Thread
from flask import Flask, Response, render_template, jsonify, request, send_from_directory
from flask_socketio import SocketIO

from unitree_sdk2py.core.channel import ChannelSubscriber, ChannelFactoryInitialize
from g1_camera_manager import G1CameraManager
from g1_remote_control import G1RemoteController
from xr_teleop_manager import XRTeleopManager

# Robot type will be set at runtime
ROBOT_TYPE = None
MOTOR_NAMES = None
MOTOR_TO_MESH = None
URDF_FILENAME = None
URDF_PATH = None
DEFAULT_PORT = None
DEFAULT_HOST = None
LowState_ = None

app = Flask(__name__)
# Use environment variable for secret key, fallback to random key for security
app.config['SECRET_KEY'] = os.getenv('FLASK_SECRET_KEY', secrets.token_hex(16))
app.config['TEMPLATES_AUTO_RELOAD'] = True
socketio = SocketIO(app, cors_allowed_origins="*", logger=False, engineio_logger=False)

# Configure logging to suppress routine werkzeug messages
log = logging.getLogger('werkzeug')
log.setLevel(logging.ERROR)

# Global variable to store latest motor data
motor_data = {
    'temperatures': [],
    'positions': [],
    'timestamp': 0
}
data_lock = Lock()
UPDATE_INTERVAL = 0.05  # Default 20 Hz UI update rate (G1 rt/lowstate runs at ~1000 Hz)
_subscriber_ref = None
xr_teleop_manager = None
camera_manager = G1CameraManager()
remote_controller = None


def load_robot_config(robot_type):
    """Load configuration based on robot type."""
    global ROBOT_TYPE, MOTOR_NAMES, MOTOR_TO_MESH, URDF_FILENAME, URDF_PATH, DEFAULT_PORT, DEFAULT_HOST, LowState_
    
    ROBOT_TYPE = robot_type.upper()
    
    if ROBOT_TYPE == 'G1':
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_ as G1_LowState
        from config_g1 import (
            MOTOR_NAMES as G1_MOTOR_NAMES,
            MOTOR_TO_MESH as G1_MOTOR_TO_MESH,
            URDF_FILENAME as G1_URDF_FILENAME,
            URDF_PATH as G1_URDF_PATH,
            DEFAULT_PORT as G1_DEFAULT_PORT,
            DEFAULT_HOST as G1_DEFAULT_HOST
        )
        LowState_ = G1_LowState
        MOTOR_NAMES = G1_MOTOR_NAMES
        MOTOR_TO_MESH = G1_MOTOR_TO_MESH
        URDF_FILENAME = G1_URDF_FILENAME
        URDF_PATH = G1_URDF_PATH
        DEFAULT_PORT = G1_DEFAULT_PORT
        DEFAULT_HOST = G1_DEFAULT_HOST
        
    elif ROBOT_TYPE == 'H1':
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_ as H1_LowState
        from config_h1 import (
            MOTOR_NAMES as H1_MOTOR_NAMES,
            MOTOR_TO_MESH as H1_MOTOR_TO_MESH,
            URDF_FILENAME as H1_URDF_FILENAME,
            URDF_PATH as H1_URDF_PATH,
            DEFAULT_PORT as H1_DEFAULT_PORT,
            DEFAULT_HOST as H1_DEFAULT_HOST
        )
        LowState_ = H1_LowState
        MOTOR_NAMES = H1_MOTOR_NAMES
        MOTOR_TO_MESH = H1_MOTOR_TO_MESH
        URDF_FILENAME = H1_URDF_FILENAME
        URDF_PATH = H1_URDF_PATH
        DEFAULT_PORT = H1_DEFAULT_PORT
        DEFAULT_HOST = H1_DEFAULT_HOST
        
    else:
        raise ValueError(f"Unknown robot type: {robot_type}. Must be 'g1' or 'h1'")


def low_state_callback(msg):
    """Process received LowState data and update dashboard."""
    global motor_data

    if hasattr(msg, 'motor_state') and len(msg.motor_state) > 0:
        temps = []
        positions = []
        for i, motor in enumerate(msg.motor_state):
            # G1: Only process motors 0-28 (29 actual motors with DOF)
            # H1: Process all motors we have mappings for
            if ROBOT_TYPE == 'G1' and i >= 29:
                continue
            if ROBOT_TYPE == 'H1' and i >= len(MOTOR_NAMES):
                continue
                
            motor_info = {
                'motor_id': i,
                'motor_name': MOTOR_NAMES.get(i, f'Motor {i}'),
                'mesh_name': MOTOR_TO_MESH.get(i, ''),
            }
            
            # Add temperature data - handle both G1 and H1 formats
            if hasattr(motor, 'temperature'):
                temp = motor.temperature
                try:
                    # Try array format (like G1 with [surface, winding])
                    if hasattr(temp, '__len__') and len(temp) >= 2:
                        motor_info['surface'] = int(temp[0])
                        motor_info['winding'] = int(temp[1])
                        motor_info['temp1'] = int(temp[0])
                        motor_info['temp2'] = int(temp[1])
                        motor_info['avg'] = (int(temp[0]) + int(temp[1])) / 2.0
                    elif hasattr(temp, '__len__') and len(temp) == 1:
                        # Single temperature value in array
                        motor_info['surface'] = int(temp[0])
                        motor_info['winding'] = int(temp[0])
                        motor_info['temp1'] = int(temp[0])
                        motor_info['temp2'] = int(temp[0])
                        motor_info['avg'] = int(temp[0])
                    else:
                        # Single temperature value (not array) - H1 format
                        motor_info['surface'] = int(temp)
                        motor_info['winding'] = int(temp)
                        motor_info['temp1'] = int(temp)
                        motor_info['temp2'] = int(temp)
                        motor_info['avg'] = int(temp)
                except (TypeError, AttributeError):
                    # Fallback: treat as single value
                    motor_info['surface'] = int(temp)
                    motor_info['winding'] = int(temp)
                    motor_info['temp1'] = int(temp)
                    motor_info['temp2'] = int(temp)
                    motor_info['avg'] = int(temp)

            # Add position data
            if hasattr(motor, 'q'):
                motor_info['position'] = float(motor.q)
                positions.append({
                    'motor_id': i,
                    'position': float(motor.q),
                    'link_name': MOTOR_TO_MESH.get(i, None),
                })
            
            # Add velocity and torque for future use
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

        # Emit data to all connected clients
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
    if ROBOT_TYPE == 'G1':
        return render_template('index_g1.html')
    else:  # H1
        return render_template('index_h1.html')


@app.route('/api/motors')
def get_motors():
    """API endpoint to get current motor data."""
    with data_lock:
        return jsonify(motor_data)


@app.route('/api/motor_mapping')
def get_motor_mapping():
    """API endpoint to get motor-to-mesh mapping."""
    return jsonify({
        'motor_names': MOTOR_NAMES,
        'motor_to_mesh': MOTOR_TO_MESH
    })


@app.route('/assets/<path:filename>')
def serve_assets(filename):
    """Serve STL files and other assets."""
    import os
    assets_path = os.path.join(os.path.dirname(__file__), 'assets')
    return send_from_directory(assets_path, filename)


@app.route('/api/urdf')
def get_urdf():
    """Serve the URDF file for parsing."""
    urdf_path = os.path.join(os.path.dirname(__file__), URDF_PATH, URDF_FILENAME)
    try:
        with open(urdf_path, 'r') as f:
            return f.read(), 200, {'Content-Type': 'application/xml'}
    except Exception as e:
        return jsonify({'error': str(e)}), 404


@app.route('/assets/js/<path:filename>')
def serve_js(filename):
    """Serve JavaScript files for offline support."""
    js_path = os.path.join(os.path.dirname(__file__), 'assets', 'js')
    return send_from_directory(js_path, filename)


@app.route('/api/xr_teleop/status')
def xr_teleop_status():
    """Return current XR Teleoperate status, Quest 3 URL, and recent logs."""
    if xr_teleop_manager is None:
        return jsonify({'error': 'XR Teleoperate is only configured for G1'}), 400
    return jsonify(xr_teleop_manager.get_status())


@app.route('/api/xr_teleop/launch', methods=['POST'])
def xr_teleop_launch():
    """Launch XR Teleoperate in Sports mode (--motion, G1_29, no hands)."""
    if xr_teleop_manager is None:
        return jsonify({'ok': False, 'error': 'XR Teleoperate is only configured for G1'}), 400
    body = request.get_json(silent=True) or {}
    input_mode = body.get('input_mode', 'hand')
    display_mode = body.get('display_mode', 'pass-through')
    frequency = body.get('frequency', 30.0)
    result = xr_teleop_manager.launch(
        input_mode=input_mode,
        display_mode=display_mode,
        frequency=frequency,
    )
    status_code = 200 if result.get('ok') else 400
    return jsonify(result), status_code


@app.route('/api/xr_teleop/start_tracking', methods=['POST'])
def xr_teleop_start_tracking():
    """Send CMD_START ('r') over IPC to start syncing G1 arms with Quest 3."""
    if xr_teleop_manager is None:
        return jsonify({'ok': False, 'error': 'XR Teleoperate is only configured for G1'}), 400
    result = xr_teleop_manager.start_tracking()
    status_code = 200 if result.get('ok') else 400
    return jsonify(result), status_code


@app.route('/api/xr_teleop/stop', methods=['POST'])
def xr_teleop_stop():
    """Gracefully stop XR Teleoperate (homes arms and releases arm_sdk weight)."""
    if xr_teleop_manager is None:
        return jsonify({'ok': False, 'error': 'XR Teleoperate is only configured for G1'}), 400
    result = xr_teleop_manager.stop()
    status_code = 200 if result.get('ok') else 400
    return jsonify(result), status_code


@app.route('/api/camera/stream')
def camera_stream():
    """Live MJPEG color stream from G1 head camera (RealSense D435i or VideoClient)."""
    try:
        fps = float(request.args.get('fps', 15))
    except (TypeError, ValueError):
        fps = 15.0
    return Response(
        camera_manager.stream_generator(target_fps=fps),
        mimetype='multipart/x-mixed-replace; boundary=frame',
        headers={
            'Cache-Control': 'no-store, no-cache, must-revalidate, max-age=0',
            'Pragma': 'no-cache',
            'X-Accel-Buffering': 'no',
        },
    )


@app.route('/api/camera/depth/stream')
def camera_depth_stream():
    """Live MJPEG colorized depth stream from RealSense D435i (via g1-platform)."""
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
    """Single JPEG frame from G1 head camera."""
    frame = camera_manager.fetch_frame(max_age=0.05)
    if frame is None:
        return jsonify({'error': camera_manager.get_info().get('error') or 'Camera frame unavailable'}), 503
    headers = {'Cache-Control': 'no-store'}
    if request.args.get('download'):
        headers['Content-Disposition'] = f'attachment; filename="g1_camera_{int(time.time())}.jpg"'
    return Response(frame, mimetype='image/jpeg', headers=headers)


@app.route('/api/camera/info')
def camera_info():
    """Return G1 head camera status and stream metadata."""
    return jsonify(camera_manager.get_info())


@app.route('/api/remote/status')
def remote_status():
    """Return current G1 remote control state, FSM mode, and arm action status."""
    if remote_controller is None:
        return jsonify({'error': 'Remote control is only configured for G1'}), 400
    return jsonify(remote_controller.get_status())


@app.route('/api/remote/command', methods=['POST'])
def remote_command():
    """Trigger a G1 remote control command via Direct SDK RPC or Virtual RC DDS."""
    if remote_controller is None:
        return jsonify({'ok': False, 'error': 'Remote control is only configured for G1'}), 400
    body = request.get_json(silent=True) or {}
    cmd_id = body.get('command')
    transport = body.get('transport', 'sdk')
    if not cmd_id:
        return jsonify({'ok': False, 'error': 'Missing command'}), 400
    result = remote_controller.trigger_command(cmd_id, transport=transport)
    return jsonify(result), (200 if result.get('ok') else 400)


@app.route('/api/remote/cancel', methods=['POST'])
def remote_cancel():
    """Cancel any active timed RC key hold."""
    if remote_controller is None:
        return jsonify({'ok': False, 'error': 'Remote control unavailable'}), 400
    remote_controller.cancel_active()
    return jsonify({'ok': True})


@app.route('/api/remote/estop', methods=['POST'])
def remote_estop():
    """Emergency soft-stop: stop XR teleop, zero sticks, send L2+B, and call LocoClient.Damp()."""
    if remote_controller is None:
        return jsonify({'ok': False, 'error': 'Remote control unavailable'}), 400
    result = remote_controller.trigger_estop()
    return jsonify(result)


@app.route('/api/mode/dev', methods=['POST'])
def mode_dev():
    """Release built-in motion control and enter Development / Low-Level SDK Mode."""
    if remote_controller is None:
        return jsonify({'ok': False, 'error': 'Remote control unavailable'}), 400
    result = remote_controller.enter_dev_mode()
    return jsonify(result), (200 if result.get('ok') else 400)


@socketio.on('rc_sticks')
def handle_rc_sticks(data):
    """Receive virtual dual joystick updates from Web UI."""
    if remote_controller is None or not isinstance(data, dict):
        return
    remote_controller.set_sticks(
        data.get('lx', 0.0),
        data.get('ly', 0.0),
        data.get('rx', 0.0),
        data.get('ry', 0.0),
        transport=data.get('transport', 'rc'),
    )


@socketio.on('rc_raw')
def handle_rc_raw(data):
    """Receive raw RC button hold state from Web UI."""
    if remote_controller is None or not isinstance(data, dict):
        return
    remote_controller.set_raw_keys(data.get('keys', []))


@socketio.on('connect')
def handle_socketio_connect():
    """Send latest XR Teleoperate and G1 Remote Control status to newly connected clients."""
    if xr_teleop_manager is not None:
        socketio.emit('xr_teleop_status', xr_teleop_manager.get_status())
    if remote_controller is not None:
        socketio.emit('remote_status', remote_controller.get_status())



def run_flask_app():
    """Run the Flask application."""
    socketio.run(app, host=DEFAULT_HOST, port=DEFAULT_PORT, debug=False, allow_unsafe_werkzeug=True)


def main():
    global UPDATE_INTERVAL, xr_teleop_manager, remote_controller
    # Parse command line arguments
    parser = argparse.ArgumentParser(description='Unitree Robot 3D Motor Dashboard')
    parser.add_argument('--robot', '-r', type=str, choices=['g1', 'h1'], required=True,
                        help='Robot type: g1 or h1')
    parser.add_argument('--interface', '-i', type=str, default=None,
                        help='Network interface (e.g., en0, eth0, enp3s0)')
    parser.add_argument('--rate', type=float, default=20.0,
                        help='Maximum dashboard update rate in Hz (default: 20.0)')
    args = parser.parse_args()
    UPDATE_INTERVAL = (1.0 / args.rate) if args.rate > 0 else 0.0
    
    # Load robot configuration
    try:
        load_robot_config(args.robot)
        print(f"Loaded configuration for {ROBOT_TYPE} robot")
    except Exception as e:
        print(f"Error loading robot configuration: {e}")
        sys.exit(1)
    
    print(f"Using network interface: {args.interface}")

    if ROBOT_TYPE == 'G1':
        xr_teleop_manager = XRTeleopManager(
            network_interface=args.interface or 'eth0',
            on_status_change=lambda st: socketio.emit('xr_teleop_status', st),
        )
        print(f"XR Teleoperate manager ready (Quest 3 URL: {xr_teleop_manager.vuer_url})")
    
    # Initialize robot subscriber
    try:
        init_robot_subscriber(args.interface)
    except Exception as e:
        print(f"Error initializing robot connection: {e}")
        print("Starting dashboard anyway (no live data will be available)")

    if ROBOT_TYPE == 'G1':
        remote_controller = G1RemoteController(
            on_status_change=lambda st: socketio.emit('remote_status', st),
            estop_hook=lambda: xr_teleop_manager.stop() if xr_teleop_manager is not None else None,
        )
        remote_controller.init_dds()
        remote_controller.start()
        print("G1 Remote Control & Head Camera ready!")
    
    # Start Flask app
    print("\n" + "="*50)
    print(f"{ROBOT_TYPE} 3D Motor Temperature Dashboard")
    print("="*50)
    print(f"Dashboard available at: http://localhost:{DEFAULT_PORT}")
    print("Press Ctrl+C to exit")
    print("="*50 + "\n")
    
    try:
        run_flask_app()
    except KeyboardInterrupt:
        print("\nShutting down dashboard...")


if __name__ == "__main__":
    main()
