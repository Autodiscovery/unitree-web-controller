"""Legacy Unitree H1 profile (read-only thermal & pose monitor)."""

from config_h1 import (
    DEFAULT_HOST,
    DEFAULT_PORT,
    MOTOR_NAMES,
    MOTOR_TO_MESH,
    URDF_FILENAME,
    URDF_PATH,
)
from robots.base import RobotProfile


H1_PROFILE = RobotProfile(
    robot_type="H1",
    cli_key="h1",
    display_name="Unitree H1 (20-DOF)",
    lowstate_family="go",
    dof_count=len(MOTOR_NAMES),
    motor_names=MOTOR_NAMES,
    motor_to_mesh=MOTOR_TO_MESH,
    urdf_filename=URDF_FILENAME,
    urdf_path=URDF_PATH,
    template_name="index_h1.html",
    default_port=DEFAULT_PORT,
    default_host=DEFAULT_HOST,
    supports_g1_audio_multicast=False,
    supports_xr_teleop=False,
)
