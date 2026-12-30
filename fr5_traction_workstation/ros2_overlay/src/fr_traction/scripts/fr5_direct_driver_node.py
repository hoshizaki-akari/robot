#!/usr/bin/env python3
"""Single-owner FR5 feedback, native drag and Cartesian-servo bridge."""

import ctypes
import inspect
import json
import math
import os
import select
import socket
import sys
import threading
import time
import types
import xmlrpc.client
from pathlib import Path

import rclpy
from controller_manager_msgs.srv import SwitchController
from fairino_msgs.msg import PoseTwist
from fr_traction.msg import TractionCommand
from geometry_msgs.msg import Twist, TwistStamped, Vector3, Wrench, WrenchStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Int8
from std_srvs.srv import Trigger


def _load_robot_sdk(path):
    if path not in sys.path:
        sys.path.insert(0, path)
    # The vendor file imports one unused Cython option even though runtime is
    # pure Python/XML-RPC. Keep deployment independent of a compiler package.
    for name in ("Cython", "Cython.Compiler", "Cython.Compiler.Options"):
        sys.modules.setdefault(name, types.ModuleType(name))
    sys.modules["Cython.Compiler.Options"].error_on_unknown_names = False
    from fairino import Robot  # pylint: disable=import-outside-toplevel

    return Robot


def _take_realtime_frames(buffer, packet_type):
    """Consume complete 20004 frames, leaving a partial frame for the next recv."""
    packet_size = ctypes.sizeof(packet_type)
    while buffer:
        start = buffer.find(b"\x5a\x5a")
        if start < 0:
            buffer[:] = b"\x5a" if buffer[-1] == 0x5A else b""
            return
        del buffer[:start]
        if len(buffer) < 5:
            return
        frame_size = int.from_bytes(buffer[3:5], "little") + 7
        if not packet_size <= frame_size <= 8192:
            del buffer[0]
            continue
        if len(buffer) < frame_size:
            return
        checksum = int.from_bytes(buffer[frame_size - 2:frame_size], "little")
        if (sum(buffer[:frame_size - 2]) & 0xFFFF) != checksum:
            del buffer[0]
            continue
        packet = packet_type.from_buffer_copy(buffer)
        del buffer[:frame_size]
        yield packet


def _reconnecting_sdk(robot_module, ip, timeout, logger):
    packet_type = getattr(robot_module, "RobotStatePkg", None)
    if not isinstance(packet_type, type) or not issubclass(packet_type, ctypes.Structure):
        logger.warning("FR5 SDK does not expose RobotStatePkg; using its own realtime receiver.")
        return robot_module.RPC(ip)

    class ReconnectingRPC(robot_module.RPC):
        def robot_state_routine_thread(self):
            # The pinned SDK starts this override from its constructor. Keep a
            # single receiver and close its socket before every reconnect.
            self.thread = threading.current_thread()
            retry_delay = 0.25
            outage = False
            while not self.stop_event.is_set():
                try:
                    with socket.create_connection((self.ip_address, self.ROBOT_REALTIME_PORT), timeout) as stream:
                        stream.settimeout(min(timeout, 0.25))
                        buffer = bytearray()
                        last_frame_at = time.monotonic()
                        last_counter = None
                        while not self.stop_event.is_set():
                            try:
                                chunk = stream.recv(8192)
                            except socket.timeout:
                                chunk = None
                            if chunk == b"":
                                raise ConnectionError("peer closed realtime stream")
                            if chunk:
                                buffer.extend(chunk)
                                for packet in _take_realtime_frames(buffer, packet_type):
                                    if packet.frame_cnt == last_counter:
                                        continue
                                    last_counter = packet.frame_cnt
                                    last_frame_at = time.monotonic()
                                    self.robot_state_pkg = packet
                                    retry_delay = 0.25
                                    if outage:
                                        logger.info("FR5 20004 reconnected and received a valid realtime frame.")
                                        outage = False
                            if time.monotonic() - last_frame_at >= timeout:
                                raise TimeoutError("no advancing valid realtime frame")
                except OSError as error:
                    if not outage and not self.stop_event.is_set():
                        logger.warning(f"FR5 20004 realtime connection lost: {error}. Reconnecting.")
                        outage = True
                    self.stop_event.wait(retry_delay)
                    retry_delay = min(retry_delay * 2, 2.0)

        def CloseRPC(self):  # noqa: N802 - vendor SDK method name.
            self.stop_event.set()
            if self.thread.is_alive():
                self.thread.join(timeout=timeout + 0.5)

    return ReconnectingRPC(ip)


def _quaternion_from_rpy_degrees(roll, pitch, yaw):
    roll, pitch, yaw = map(math.radians, (roll, pitch, yaw))
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _custom_drag_wrench_to_base(wrench, pose):
    """Convert the drag-only tool frame, rotated 180 deg about Z, to base."""
    roll, pitch, yaw = map(math.radians, pose[3:6])
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rotation = (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )
    result = []
    for start in (0, 3):
        # R_tool_custom = diag(-1, -1, 1); no moment-arm term since
        # the drag reference has zero translation from the tool origin.
        vector = (-wrench[start], -wrench[start + 1], wrench[start + 2])
        result.extend(sum(row[i] * vector[i] for i in range(3)) for row in rotation)
    return result


class _TimeoutTransport(xmlrpc.client.Transport):
    """Apply a real socket timeout to the vendor SDK's command connection."""

    def __init__(self, timeout_s):
        super().__init__()
        self._timeout_s = timeout_s
        self.stage = "idle"

    def make_connection(self, host):
        connection = super().make_connection(host)
        if connection.sock is not None:
            # An idle HTTP socket is writable even after its peer sent FIN.
            # An idle readable socket has EOF or unsolicited data. Retire it
            # before sending a new command, without replaying any request.
            if select.select([connection.sock], [], [], 0)[0]:
                self.close()
                connection = super().make_connection(host)
        connection.timeout = self._timeout_s
        if connection.sock is not None:
            connection.sock.settimeout(self._timeout_s)
        if self.stage == "preparing connection":
            if connection.sock is None:
                self.stage = "TCP connect"
                connection.connect()
            self.stage = "sending HTTP request"
        return connection

    def request(self, host, handler, request_body, verbose=False):
        # A disconnect can happen after the controller accepted a command.
        # Leave retry decisions to the driver, especially for motion commands.
        self.stage = "preparing request"
        return self.single_request(host, handler, request_body, verbose)

    def send_request(self, host, handler, request_body, verbose):
        self.stage = "preparing connection"
        connection = super().send_request(host, handler, request_body, verbose)
        self.stage = "response headers"
        return connection

    def parse_response(self, response):
        self.stage = "response body"
        return super().parse_response(response)


# Kept as a numeric fallback for the driver-only tests using the previous
# installed ROS message. The rebuilt interface defines this exact constant.
_HOLD_JOG = getattr(TractionCommand, "HOLD_JOG", 8)
_HOLD_MOTION_MODES = (_HOLD_JOG, TractionCommand.DIRECTION_SEARCH)


class _ServoConnectTimeout(RuntimeError):
    """TCP connect failed before sending a ServoCart request."""


class _RealtimeStateStale(RuntimeError):
    pass
_HOLD_INTENT_MAX_AGE_S = 0.20


class Fr5DirectDriver(Node):
    """Own the FR SDK connection and expose the existing ROS interface."""

    def __init__(self):
        # Refuse stale generated ROS interfaces before opening the SDK.
        from fr_traction.srv import WorkstationPowerOff
        super().__init__("fr5_direct_driver")
        robot_ip = self.declare_parameter("robot_ip", "192.168.58.2").value
        sdk_path = self.declare_parameter(
            "sdk_python_path",
            os.environ.get("FR5_SDK_PYTHON_PATH", ""),
        ).value
        if not sdk_path:
            raise RuntimeError(
                "sdk_python_path is empty; run the deployment setup or set "
                "FR5_SDK_PYTHON_PATH"
            )
        self._rate_hz = float(self.declare_parameter("update_rate_hz", 100.0).value)
        self._motion_rate_hz = float(
            self.declare_parameter("motion_rate_hz", 25.0).value
        )
        if not math.isfinite(self._motion_rate_hz) or self._motion_rate_hz <= 0.0:
            raise ValueError("motion_rate_hz must be positive")
        self._motion_period_s = 1.0 / self._motion_rate_hz
        self._command_timeout = float(
            self.declare_parameter("command_timeout_s", 0.10).value
        )
        self._command_rpc_timeout_s = float(
            self.declare_parameter("command_rpc_timeout_s", 1.5).value
        )
        self._startup_rpc_timeout_s = float(
            self.declare_parameter("startup_rpc_timeout_s", 10.0).value
        )
        self._allow_existing_force_reference = bool(
            self.declare_parameter("allow_existing_force_reference", True).value
        )
        if (
            not math.isfinite(self._command_rpc_timeout_s)
            or self._command_rpc_timeout_s <= 0.0
        ):
            raise ValueError("command_rpc_timeout_s must be positive")
        if not math.isfinite(self._startup_rpc_timeout_s) or self._startup_rpc_timeout_s <= 0.0:
            raise ValueError("startup_rpc_timeout_s must be positive")
        self._max_speed = float(
            self.declare_parameter("max_linear_speed_mps", 0.025).value
        )
        # The short Tool Z- direction search has its own planned profile.
        # Keep its allowance separate from the normal traction speed bound.
        self._direction_search_max_speed = self._bounded_positive_parameter(
            "direction_search_max_speed_mps", 0.12, 0.12
        )
        self._direction_search_max_travel_m = self._bounded_positive_parameter(
            "direction_search_max_travel_m", 0.30, 0.30
        )
        self._direction_search_max_duration_s = self._bounded_positive_parameter(
            "direction_search_max_duration_s", 5.0, 5.0
        )
        self._max_servo_tracking_error_mm = self._bounded_positive_parameter(
            "max_servo_tracking_error_mm", 5.0, 10.0
        )
        self._hold_to_move = bool(self.declare_parameter("hold_to_move", False).value)
        # Keep the historical, physically calibrated base displacement sign
        # explicit at the SDK boundary so the force controller's physical
        # direction remains the same as the direction shown in base_link.
        self._base_servo_sign = float(
            self.declare_parameter("base_servo_sign", -1.0).value
        )
        if (
            not math.isfinite(self._base_servo_sign)
            or abs(abs(self._base_servo_sign) - 1.0) > 1e-9
        ):
            raise ValueError("base_servo_sign must be either -1.0 or 1.0")
        self._return_speed_mm_s = float(
            self.declare_parameter("return_speed_mm_s", 20.0).value
        )
        self._return_acceleration_mm_s2 = float(
            self.declare_parameter("return_acceleration_mm_s2", 100.0).value
        )
        if not math.isfinite(self._return_speed_mm_s) or self._return_speed_mm_s <= 0.0:
            raise ValueError("return_speed_mm_s must be positive")
        if (
            not math.isfinite(self._return_acceleration_mm_s2)
            or self._return_acceleration_mm_s2 <= 0.0
        ):
            raise ValueError("return_acceleration_mm_s2 must be positive")
        self._tension_search_max_mm = float(
            self.declare_parameter("tension_search_max_mm", 30.0).value
        )
        fixed_zero_pose = list(
            self.declare_parameter(
                "fixed_zero_pose_mm_deg",
                [
                    500.7035522460938,
                    -371.84417724609375,
                    276.12460327148436,
                    -93.77832794189455,
                    1.9229726791381836,
                    -133.9364776611328,
                ],
            ).value
        )
        if len(fixed_zero_pose) != 6 or not all(
            math.isfinite(float(value)) for value in fixed_zero_pose
        ):
            raise ValueError("fixed_zero_pose_mm_deg must contain six finite values")
        self._fixed_zero_pose = [float(value) for value in fixed_zero_pose]
        default_zero_pose_file = os.path.join(
            os.path.expanduser("~"), ".local", "state", "fr5-traction", "zero_pose.json"
        )
        self._zero_pose_file = Path(
            os.path.expanduser(
                str(self.declare_parameter("zero_pose_file", default_zero_pose_file).value)
            )
        )
        self._realtime_state_timeout_s = float(
            self.declare_parameter("realtime_state_timeout_s", 0.5).value
        )
        if (
            not math.isfinite(self._realtime_state_timeout_s)
            or self._realtime_state_timeout_s <= 0.0
        ):
            raise ValueError("realtime_state_timeout_s must be positive")
        self._native_drag_mass = self._six_finite_parameter(
            "native_drag_mass", [8.0, 8.0, 8.0, 0.5, 0.5, 0.1]
        )
        self._native_drag_damping = self._six_finite_parameter(
            "native_drag_damping", [120.0, 120.0, 120.0, 5.0, 5.0, 1.0]
        )
        self._native_drag_stiffness = self._six_finite_parameter(
            "native_drag_stiffness", [0.0] * 6
        )
        # The SDK's native drag thresholds refer to its own force processing,
        # not the raw ft_sensor_data stream or the manager's software tare.
        # Use the vendor's calibrated native drag thresholds (5 N / 5 Nm).
        self._native_drag_threshold = self._six_finite_parameter(
            "native_drag_threshold", [5.0, 5.0, 5.0, 5.0, 5.0, 5.0]
        )
        # The observed native drag motion has inverted tool X/Y signs while Z
        # agrees. Try a 180-degree tool-Z reference for this mode only; the
        # firmware's physical direction still requires a short on-robot check.
        self._native_drag_tool_xy_flip = bool(
            self.declare_parameter("native_drag_tool_xy_flip", True).value
        )
        self._native_drag_start_confirm_timeout_s = float(
            self.declare_parameter("native_drag_start_confirm_timeout_s", 2.0).value
        )
        if (
            not math.isfinite(self._native_drag_start_confirm_timeout_s)
            or self._native_drag_start_confirm_timeout_s <= 0.0
        ):
            raise ValueError("native_drag_start_confirm_timeout_s must be positive")
        if any(value <= 0.0 for value in self._native_drag_threshold):
            raise ValueError("native_drag_threshold must contain positive values")
        self._native_drag_max_force_n = float(
            self.declare_parameter("native_drag_max_force_n", 50.0).value
        )
        self._native_drag_max_joint_speed_deg_s = float(
            self.declare_parameter(
                "native_drag_max_joint_speed_deg_s", 50.0
            ).value
        )
        if (
            not math.isfinite(self._native_drag_max_force_n)
            or self._native_drag_max_force_n <= 0.0
        ):
            raise ValueError("native_drag_max_force_n must be positive")
        if (
            not math.isfinite(self._native_drag_max_joint_speed_deg_s)
            or self._native_drag_max_joint_speed_deg_s <= 0.0
        ):
            raise ValueError(
                "native_drag_max_joint_speed_deg_s must be positive"
            )

        robot_module = _load_robot_sdk(str(sdk_path))
        self._robot_ip = str(robot_ip)
        self._robot = _reconnecting_sdk(
            robot_module, self._robot_ip, self._realtime_state_timeout_s, self.get_logger()
        )
        # The vendor constructor restores an XML-RPC proxy with no timeout.
        # A lost ServoMoveEnd response can then block every ROS service in this
        # node indefinitely. Replace the command proxy independently of the
        # reconnecting realtime-state receiver owned by this SDK instance.
        # FT_SetRCS is a startup/configuration RPC and can take longer than a
        # real-time motion command while the FR5 controller initializes. Use a
        # separate generous timeout here, then switch to the short runtime
        # timeout for ServoCart/ServoMoveEnd and other operating calls.
        self._reset_command_proxy(self._startup_rpc_timeout_s)
        try:
            rcs_code = self._robot.FT_SetRCS(1, [0.0] * 6)
        except (OSError, xmlrpc.client.Error) as error:
            if not self._allow_existing_force_reference:
                raise
            # Some FR5/KWR75D firmware responds to ordinary XML-RPC calls but
            # does not reply to a repeated FT_SetRCS command. In that case the
            # reference selected by the previous successful setup remains in
            # the controller. Continue with an explicit warning; connection
            # and motion RPC failures are still fatal or faulted normally.
            self.get_logger().warning(
                f"FT_SetRCS(base_link) did not respond; using existing force "
                f"reference because allow_existing_force_reference is enabled: {error}"
            )
            rcs_code = 0
        if rcs_code != 0:
            if int(rcs_code) == 14:
                raise RuntimeError(
                    "FT_SetRCS(base_link) returned SDK error 14 (interface "
                    "execution failed). Check the FR5 WebApp/teach pendant "
                    "alarm and live controller status, clear the controller "
                    "fault there, then restart the ROS stack. Startup is "
                    "stopped because the force reference was not confirmed."
                )
            raise RuntimeError(f"FT_SetRCS(base_link) failed: {rcs_code}")
        self._reset_command_proxy()

        self._joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self._manual_handoff_pub = self.create_publisher(
            Int8, "/controller_manager/manual_handoff_status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._manual_handoff_pub.publish(Int8(data=0))
        self._command_link_recovered_pub = self.create_publisher(
            Empty, "/controller_manager/command_link_recovered", 10
        )
        self._robot_mode_pub = self.create_publisher(Int8, "/controller_manager/robot_mode", 1)
        self._wrench_pub = self.create_publisher(
            WrenchStamped, "/controller_manager/wrench", 10
        )
        profile = self.declare_parameter("pose_wrench_profile", "").value
        self._pose_wrench_model = None
        if profile:
            from fr_traction.msg import PoseCompensatedWrench
            from pose_wrench_compensation import PoseWrenchCompensation

            self._pose_wrench_model = PoseWrenchCompensation(profile)
            self._pose_wrench_message_type = PoseCompensatedWrench
            self._pose_wrench_pub = self.create_publisher(
                PoseCompensatedWrench, "/controller_manager/pose_compensated_wrench", 10
            )
            self.get_logger().info(f"Pose wrench compensation loaded: {profile}")
        self._teach_drag_exit_pub = self.create_publisher(
            WrenchStamped, "/controller_manager/teach_drag_exit_wrench", 10
        )
        self._teach_drag_seen = False
        self._teach_drag_ignore_until_clear = False
        self._teach_drag_motion_blocked = False
        self._native_physical_teach_confirmed = False
        self._last_teach_probe_at = 0.0
        self._teach_probe_warned = False
        self._ee_pub = self.create_publisher(
            PoseTwist, "/controller_manager/ee_state", 10
        )
        health_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._health_pub = self.create_publisher(
            Bool, "/controller_manager/healthy", health_qos
        )
        self._physical_teach_pub = self.create_publisher(
            Bool, "/controller_manager/physical_teach_drag_active", health_qos
        )
        self._physical_teach_reported = None
        if self._hold_to_move:
            self._hold_feedback_pub = self.create_publisher(
                Bool, "/controller_manager/hold_feedback_ready", 10
            )
            if self.declare_parameter("local_timed_hold_intent", False).value:
                from fr_traction.msg import TimedHoldIntent

                self.create_subscription(
                    TimedHoldIntent, "/traction/local_hold_intent", self._on_local_hold_intent, 1
                )
            else:
                self.create_subscription(Int8, "/traction/hold_intent", self._on_hold_intent, 1)
            self._hold_next_status_at = 0.0
            self._hold_joint_frame = None
            self._hold_intent_direction = 0
            self._hold_intent_at = 0.0
            self._hold_input_armed = False
            self._hold_feedback_interrupted = False
        self.create_subscription(
            TwistStamped,
            "/controller_manager/command_cart_vel_stamped",
            self._on_stamped_twist,
            1,
        )
        self.create_subscription(
            TractionCommand, "/traction/command", self._on_traction_command, 1
        )
        self.create_service(
            SwitchController,
            "/controller_manager/switch_controller",
            self._on_switch,
        )
        self.create_service(
            Trigger, "/traction/auto_recovery_check", self._on_auto_recovery_check
        )
        self.create_service(Trigger, "/traction/workstation_power_status", self._on_workstation_power_status)
        self.create_service(Trigger, "/traction/workstation_power_on", self._on_workstation_power_on)
        self.create_service(WorkstationPowerOff, "/traction/workstation_power_off", self._on_workstation_power_off)
        self.create_service(
            Trigger,
            "/traction/hardware_emergency_stop",
            self._on_hardware_emergency_stop,
        )
        self.create_service(
            Trigger,
            "/traction/hardware_emergency_recover",
            self._on_hardware_emergency_recover,
        )
        self.create_service(
            Trigger,
            "/traction/native_drag_start",
            self._on_native_drag_start,
        )
        self.create_service(
            Trigger,
            "/traction/native_drag_stop",
            self._on_native_drag_stop,
        )
        self.create_service(
            Trigger, "/traction/native_drag_gate_stop", self._on_native_drag_gate_stop
        )
        calibration_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool,
            "/traction/slack_calibration",
            self._on_slack_calibration,
            calibration_qos,
        )
        self.create_service(
            Trigger,
            "/traction/auto_tension_tool_z_minus",
            self._on_auto_tension,
        )
        self.create_service(
            Trigger,
            "/traction/auto_tension_tool_y_minus",
            self._on_auto_tension_tool_y,
        )
        self.create_service(
            Trigger,
            "/traction/auto_tension_base_z_minus",
            self._on_auto_tension_base,
        )

        self._twist = Twist()
        self._traction_mode = TractionCommand.DISABLED
        self._direction_search_started_at = None
        self._direction_search_start_pose = None
        self._direction_search_stopped = False
        self._last_command_at = 0.0
        self._velocity_epoch_ns = self.get_clock().now().nanoseconds
        self._last_motion_at = 0.0
        self._cartesian_target_pose = None
        self._tracking_limit_since = None
        self._tracking_limit_anchor_pose = None
        self._next_motion_at = 0.0
        self._motion_statistics_since = 0.0
        self._motion_statistics_packets = 0
        self._motion_statistics_nonzero_packets = 0
        self._motion_statistics_max_rpc_s = 0.0
        self._servo_enabled = False
        self._servo_cleanup_pending = False
        self._fault_manual_handoff_pending = False
        self._manual_retry_at = None
        self._manual_retry_delay_s = 2.0
        self._manual_retry_confirm_after = 0.0
        self._command_fault_at = None
        self._command_handoff_at = None
        self._command_still_since = None
        self._servo_stop_failed = False
        self._motion_recovery_generation = 0
        self._motion_recovery_active = False
        self._motion_recovery_velocity = [0.0, 0.0, 0.0]
        self._native_drag_active = False
        self._last_native_drag_status = None
        self._force_reference_custom_active = False
        self._return_active = False
        self._return_started_at = 0.0
        self._return_duration_s = 0.0
        self._return_start_pose = None
        self._return_target_pose = None
        self._auto_tension_active = False
        self._auto_tension_baseline = None
        self._auto_tension_start_pose = None
        self._auto_tension_since = None
        self._auto_tension_mode = 2
        self._auto_tension_label = "Tool Z-"
        self._auto_tension_increment = [0.0, 0.0, -0.02, 0.0, 0.0, 0.0]
        self._latest_pose = None
        self._latest_joints = None
        self._latest_joint_speeds = None
        self._latest_wrench = None
        self._last_realtime_state = None
        self._last_realtime_state_at = 0.0
        self._recovery_frame = None
        self._recovery_blocked_at = 0.0
        self._zero_pose = self._load_zero_pose()
        self._pretraction_pose = None
        self._pretraction_joints = None
        self._healthy = True
        self._hardware_fault_latched = False
        self._hardware_emergency_latched = False
        self._workstation_power_off_latched = False
        self._enable_pending_since = None
        # (most recent checked force sample, most recent contradiction).
        self._shutdown_force_check = (0, 0)
        self._last_tick = time.monotonic()
        self._feedback_stop_event = threading.Event()
        self._feedback_fault_stop_requested = threading.Event()
        self._feedback_thread = threading.Thread(
            target=self._feedback_loop, name="fr5-feedback", daemon=True
        )
        # Feedback is collected by the independent feedback thread at
        # update_rate_hz.  Motion must use its own configured cadence; tying
        # it to the feedback rate made 50 Hz Cartesian servo commands run at
        # only 25 Hz, which was felt as discrete steps during assisted drag.
        self._motion_timer = self.create_timer(
            1.0 / self._motion_rate_hz, self._tick
        )
        # A previous process can die while the FR5 controller keeps native
        # force drag enabled. Never hand control to a fresh UI in that state.
        if self._native_drag_state():
            self._native_drag_active = True
            if self._stop_native_drag_best_effort("driver startup") != 0:
                self._disable_after_failed_native_stop("driver startup")
                raise RuntimeError("FR5 native force drag remained active at startup")
        self._feedback_started_at = time.monotonic()
        self._publish_health(True)
        self._feedback_thread.start()
        self.get_logger().info(
            "FR5 direct driver connected; SDK owner is unique. "
            f"Feedback {self._rate_hz:.1f} Hz, Cartesian servo "
            f"{self._motion_rate_hz:.1f} Hz."
        )

    def _six_finite_parameter(self, name, default):
        values = list(self.declare_parameter(name, default).value)
        if len(values) != 6 or not all(
            math.isfinite(float(value)) for value in values
        ):
            raise ValueError(f"{name} must contain six finite values")
        return [float(value) for value in values]

    def _bounded_positive_parameter(self, name, default, maximum):
        value = float(self.declare_parameter(name, default).value)
        if not math.isfinite(value) or not 0.0 < value <= maximum:
            raise ValueError(f"{name} must be positive and at most {maximum}")
        return value

    def _publish_health(self, value):
        self._healthy = bool(value)
        message = Bool()
        message.data = self._healthy
        self._health_pub.publish(message)

    def _on_hold_intent(self, message):
        direction = int(message.data)
        if direction not in (-1, 0, 1):
            direction = 0
        now = time.monotonic()
        if self._hold_intent_direction != 0 and (
            now - self._hold_intent_at > _HOLD_INTENT_MAX_AGE_S
            or direction not in (0, self._hold_intent_direction)
        ):
            self._hold_input_armed = False
        if direction != self._hold_intent_direction:
            self._twist = Twist()
            self._last_command_at = 0.0
            self._velocity_epoch_ns = self.get_clock().now().nanoseconds
        if direction == 0:
            self._hold_input_armed = True
        self._hold_intent_direction = direction
        self._hold_intent_at = now

    def _on_local_hold_intent(self, message):
        age_ns = time.monotonic_ns() - message.monotonic_ns
        if message.data and not 0 <= age_ns <= int(_HOLD_INTENT_MAX_AGE_S * 1e9):
            return
        if (message.data and message.data == self._hold_intent_direction
                and self._hold_input_armed and self._motion_recovery_active
                and not self._hold_feedback_interrupted):
            # The motion executor may have been busy with a successful RPC.
            # A fresh local input is required before the bounded ramp resumes.
            self._hold_intent_at = time.monotonic()
        self._on_hold_intent(message)

    def _hold_intent_live(self, now):
        if now - self._hold_intent_at > _HOLD_INTENT_MAX_AGE_S:
            # Require a release after the loss of a held stream.
            self._hold_input_armed = False
        return self._hold_input_armed and self._hold_intent_direction != 0

    def _hold_feedback(self, now):
        frame = self._hold_joint_frame
        # The feedback thread can publish after the motion tick began.
        # Timestamp validation after the snapshot must see that newer frame.
        checked_at = max(now, time.monotonic())
        if frame is None or not 0.0 <= checked_at - frame[0] <= self._command_timeout:
            return None
        if not all(math.isfinite(value) for values in frame[1:] for value in values):
            return None
        return frame

    def _hold_feedback_ready(self, now):
        return (
            not getattr(self, "_workstation_power_off_latched", False)
            and not self._hold_feedback_interrupted and not self._hardware_fault_latched
            and not self._hardware_emergency_latched and self._hold_feedback(now) is not None
        )

    def _publish_hold_feedback(self, now):
        if now >= self._hold_next_status_at:
            self._hold_next_status_at = now + 0.05
            self._hold_feedback_pub.publish(Bool(data=self._hold_feedback_ready(now)))
            state = self._last_realtime_state
            if state is not None:
                self._robot_mode_pub.publish(Int8(data=int(state.robot_mode)))

    def _reset_command_proxy(self, timeout_s=None):
        timeout_s = self._command_rpc_timeout_s if timeout_s is None else timeout_s
        old_transport = getattr(self, "_command_transport", None)
        if old_transport is not None:
            old_transport.close()
        self._command_transport = _TimeoutTransport(timeout_s)
        self._robot.robot = xmlrpc.client.ServerProxy(
            f"http://{self._robot_ip}:20003",
            transport=self._command_transport,
        )

    def _end_servo(self, context, attempts=2):
        """End servo mode with one fresh-connection retry and bounded latency."""
        for attempt in range(attempts):
            started_at = time.monotonic()
            try:
                code = self._robot.ServoMoveEnd()
            except Exception as error:  # noqa: BLE001 - vendor transport exceptions vary.
                stage = getattr(getattr(self, "_command_transport", None), "stage", "unknown")
                self.get_logger().warning(
                    f"ServoMoveEnd during {context} failed on attempt {attempt + 1}: {error}; "
                    f"phase={stage}; elapsed={time.monotonic() - started_at:.3f} s"
                )
                self._reset_command_proxy()
                continue
            if code == 0:
                self._servo_cleanup_pending = False
                self._servo_stop_failed = False
                self._motion_statistics_since = 0.0
                return 0
            self.get_logger().warning(
                f"ServoMoveEnd during {context} returned {code} on attempt {attempt + 1}."
            )
            if attempt + 1 < attempts:
                self._reset_command_proxy()
        return -4

    def _disable_after_failed_servo_stop(self, context):
        """Remove robot enable when the controller did not confirm servo OFF."""
        retry_manual = getattr(self, "_hold_to_move", False) and not self._hardware_emergency_latched
        self._twist = Twist()
        self._last_command_at = 0.0
        self._servo_enabled = False
        self._servo_cleanup_pending = True
        self._servo_stop_failed = True
        self._hardware_fault_latched = True
        self._hardware_emergency_latched = True
        stop_code, _ = self._run_hardware_command("StopMotion")
        disable_code, _ = self._run_hardware_command("RobotEnable", 0)
        self._publish_health(False)
        self.get_logger().error(
            f"Servo stop during {context} was unconfirmed; "
            f"StopMotion result: {stop_code}, RobotEnable(0) result: {disable_code}."
        )
        if retry_manual:
            Fr5DirectDriver._schedule_manual_retry(self)

    def _stop_hold_on_invalid_feedback(self):
        # Keep the local stop visible until the manager confirms deactivation.
        frame = self._hold_joint_frame
        age = time.monotonic() - frame[0] if frame is not None else math.inf
        self._hold_feedback_interrupted = True
        self._hold_feedback_pub.publish(Bool(data=False))
        self._hold_input_armed = False
        self._twist = Twist()
        self._last_command_at = 0.0
        self._cartesian_target_pose = None
        context = "hold motion lost fresh feedback"
        if self._end_servo(context) != 0:
            self._disable_after_failed_servo_stop(context)
        else:
            self._servo_enabled = False
            Fr5DirectDriver._schedule_manual_retry(self)
        self.get_logger().warning(
            f"HOLD_FEEDBACK_LOST source=driver TCP frame age={age:.3f} s "
            f"(limit {self._command_timeout:.3f} s, invalid or stale)"
        )

    def _on_stamped_twist(self, message):
        # ROS can deliver queued samples after an XML-RPC call returns. A
        # callback's execution time is not the age of the velocity it carries.
        # Reject velocities published before the latest mode/servo handover,
        # and retain the source age in the normal command watchdog.
        source_ns = int(message.header.stamp.sec) * 1_000_000_000 + int(
            message.header.stamp.nanosec
        )
        now_ns = self.get_clock().now().nanoseconds
        if message.header.frame_id != "base_link" or source_ns <= 0:
            self._twist = Twist()
            self._last_command_at = 0.0
            return
        age_s = (now_ns - source_ns) / 1e9
        if source_ns < self._velocity_epoch_ns:
            return
        if age_s > self._command_timeout or age_s < -self._command_timeout:
            self._twist = Twist()
            self._last_command_at = 0.0
            return
        self._on_twist(message.twist)
        self._last_command_at -= max(0.0, age_s)

    def _on_twist(self, message):
        values = (
            message.linear.x,
            message.linear.y,
            message.linear.z,
            message.angular.x,
            message.angular.y,
            message.angular.z,
        )
        if all(math.isfinite(value) for value in values):
            self._twist = message
            self._last_command_at = time.monotonic()
        else:
            self._twist = Twist()
            self._last_command_at = 0.0

    def _on_traction_command(self, message):
        source_ns = int(message.header.stamp.sec) * 1_000_000_000 + int(
            message.header.stamp.nanosec
        )
        if (
            message.mode != TractionCommand.DISABLED
            and source_ns > 0
            and (self.get_clock().now().nanoseconds - source_ns) / 1e9
            > self._command_timeout
        ):
            return
        hold = getattr(self, "_hold_to_move", False)
        if hold and message.mode not in (*_HOLD_MOTION_MODES, TractionCommand.DISABLED):
            self._twist = Twist()
            self._last_command_at = 0.0
            self._traction_mode = TractionCommand.DISABLED
            return
        if message.mode in (
            TractionCommand.DISABLED,
            TractionCommand.PRETENSION,
            TractionCommand.TRACTION,
            TractionCommand.RELEASING,
            TractionCommand.DRAG,
            TractionCommand.POSITIONING,
            TractionCommand.UNLOADING,
            TractionCommand.DIRECTION_SEARCH,
            _HOLD_JOG,
        ):
            if message.mode != self._traction_mode:
                self._cartesian_target_pose = None
                # Repeated manager commands must never extend a search.
                if message.mode not in (
                    TractionCommand.DISABLED, TractionCommand.DIRECTION_SEARCH
                ):
                    self._direction_search_started_at = None
                    self._direction_search_start_pose = None
                    self._direction_search_stopped = False
                # Search and traction use different speed limits. Never
                # interpret a queued search velocity as a target command.
                self._twist = Twist()
                self._last_command_at = 0.0
                if getattr(self, "_motion_recovery_active", False):
                    self._motion_recovery_velocity = [0.0, 0.0, 0.0]
                self._velocity_epoch_ns = self.get_clock().now().nanoseconds
            self._traction_mode = message.mode
            if message.mode == TractionCommand.DISABLED:
                self._twist = Twist()
                self._last_command_at = 0.0
                if getattr(self, "_motion_recovery_active", False):
                    self._motion_recovery_velocity = [0.0, 0.0, 0.0]

    @staticmethod
    def _switch_lists(request):
        activate = list(request.activate_controllers) + list(request.start_controllers)
        deactivate = list(request.deactivate_controllers) + list(request.stop_controllers)
        return activate, deactivate

    def _on_switch(self, request, response):
        activate, deactivate = self._switch_lists(request)
        if "cartesian_velocity_controller" in activate and getattr(self, "_workstation_power_off_latched", False):
            response.ok = False
            return response
        hold = getattr(self, "_hold_to_move", False)
        if hold and "cartesian_velocity_controller" in activate and not self._hold_feedback_ready(
            time.monotonic()
        ):
            response.ok = False
            return response
        if "cartesian_velocity_controller" in activate and (
            getattr(self, "_physical_teach_reported", False)
            or int(getattr(self._robot.robot_state_pkg, "robot_state", 1)) == 4
        ):
            response.ok = False
            return response
        if "cartesian_velocity_controller" in activate and (
            self._return_active
            or self._auto_tension_active
            or self._native_drag_active
            or self._servo_cleanup_pending
            or self._hardware_fault_latched
            or self._hardware_emergency_latched
        ):
            response.ok = False
            return response
        if "cartesian_velocity_controller" in deactivate:
            if hold and getattr(self, "_servo_stop_failed", False):
                # The driver's stop and fallback have already failed. A queued
                # manager request must report that result, not spend a second
                # retry budget. Explicit hardware recovery can still end servo.
                response.ok = False
                return response
            stop_needed = self._servo_enabled or self._servo_cleanup_pending
            if stop_needed and self._end_servo("controller deactivation") != 0:
                # The controller did not confirm ServoMoveEnd. Do not keep
                # streaming Cartesian commands or report a clean stop.
                self._disable_after_failed_servo_stop("controller deactivation")
                response.ok = False
                return response
            self._servo_enabled = False
            if hold and self._hold_feedback_interrupted:
                self._hold_feedback_interrupted = False
                self._hold_feedback_pub.publish(
                    Bool(data=self._hold_feedback_ready(time.monotonic()))
                )
            self._return_active = False
            self._return_target_pose = None
            self._auto_tension_active = False
            if hold and stop_needed and "cartesian_velocity_controller" not in activate:
                if self._restore_manual_after_hold_stop() is False and not self._hardware_emergency_latched:
                    Fr5DirectDriver._schedule_manual_retry(self)
        if "cartesian_velocity_controller" in activate and not self._servo_enabled:
            mode_error = self._ensure_enabled_for_motion(0)
            if mode_error is not None:
                self.get_logger().error(mode_error)
                if hold:
                    Fr5DirectDriver._schedule_manual_retry(self)
                response.ok = False
                return response
            self._manual_retry_at = None
            Fr5DirectDriver._report_manual_handoff(self, 0)
            # The cabinet may accept the request even when its reply is lost.
            self._servo_cleanup_pending = True
            try:
                code = self._robot.ServoMoveStart()
            except Exception as error:  # noqa: BLE001 - always return a ROS response.
                self.get_logger().error(f"ServoMoveStart failed: {error}")
                self._reset_command_proxy()
                context = "unconfirmed ServoMoveStart"
                if self._end_servo(context) != 0:
                    self._disable_after_failed_servo_stop(context)
                elif hold:
                    Fr5DirectDriver._schedule_manual_retry(self)
                response.ok = False
                return response
            if code != 0:
                self._servo_cleanup_pending = False
                self.get_logger().error(f"ServoMoveStart returned {code}.")
                if hold:
                    Fr5DirectDriver._schedule_manual_retry(self)
                response.ok = False
                return response
            self._servo_enabled = True
            self._teach_drag_motion_blocked = False
            self._motion_recovery_active = False
            self._motion_recovery_velocity = [0.0, 0.0, 0.0]
            # This is the exact pose before the Cartesian force loop takes
            # control. It is intentionally separate from the slack zero.
            self._pretraction_pose = list(self._latest_pose)
            self._pretraction_joints = list(self._latest_joints)
            self._cartesian_target_pose = None
            # Contact confirmation may temporarily publish DISABLED and
            # resume search. Only a new servo activation grants a new budget.
            self._direction_search_started_at = None
            self._direction_search_start_pose = None
            self._direction_search_stopped = False
            self._last_motion_at = time.monotonic()
            self._next_motion_at = self._last_motion_at
            # A drag velocity published just before a mode switch must not
            # become the first ServoCart command of a traction task.
            self._twist = Twist()
            self._last_command_at = 0.0
            self._velocity_epoch_ns = self.get_clock().now().nanoseconds
        response.ok = True
        return response

    def _set_native_drag(self, enabled):
        """Call the controller-resident drag loop across supported SDK versions."""
        status = 1 if enabled else 0
        method = self._robot.EndForceDragControl
        # The deployed, pinned SDK has the original 9-argument API. Newer
        # FAIRINO SDK releases inserted singularity/collision flags. Inspect
        # the wrapped method so the same project remains deployable with both.
        parameter_count = len(inspect.signature(method).parameters)
        common = (
            self._native_drag_mass,
            self._native_drag_damping,
            self._native_drag_stiffness,
            self._native_drag_threshold,
            self._native_drag_max_force_n,
            self._native_drag_max_joint_speed_deg_s,
        )
        if parameter_count >= 11:
            return int(method(status, 0, 0, 0, 0, *common))
        return int(method(status, 0, 0, *common))

    def _set_drag_force_reference(self, custom):
        """Set the native drag FT frame; use bounded RPC, not SDK retry loop."""
        ref = 2 if custom else 1
        coord = [0.0, 0.0, 0.0, 0.0, 0.0, 180.0 if custom else 0.0]
        if custom:
            # A timed-out response may still mean the controller accepted the
            # command. Force the failure path to attempt a base-frame restore.
            self._force_reference_custom_active = True
        # The configuration RPC may take longer than a ServoCart command.
        self._reset_command_proxy(self._startup_rpc_timeout_s)
        try:
            proxy = getattr(self._robot, "robot", self._robot)
            code = int(proxy.FT_SetRCS(ref, coord))
        finally:
            self._reset_command_proxy()
        if code != 0:
            raise RuntimeError(f"FT_SetRCS({ref}) failed: {code}")
        self._force_reference_custom_active = custom

    def _native_drag_state(self):
        state = self._robot.GetForceAndTorqueDragState()
        self._last_native_drag_status = state
        if isinstance(state, int) and state != 0:
            raise RuntimeError(f"FR5 native drag status failed: {state}")
        if not isinstance(state, (tuple, list)) or len(state) < 3:
            raise RuntimeError(f"FR5 native drag status is unavailable: {state}")
        if int(state[0]) != 0:
            raise RuntimeError(f"FR5 native drag status failed: {state[0]}")
        if int(state[1]) not in (0, 1) or int(state[2]) not in (0, 1):
            raise RuntimeError(f"FR5 native drag status is invalid: {state}")
        return int(state[1]) == 1

    def _native_drag_diagnostics(self):
        """Capture the failed transition before OFF/cleanup changes its state."""
        status = self._last_native_drag_status
        if isinstance(status, (tuple, list)) and len(status) >= 3:
            drag_status = (
                f"dragState={status[1]}, sixDimensionalDragState={status[2]}"
            )
        else:
            drag_status = f"drag_status={status}"
        state = self._robot.robot_state_pkg
        fields = ("main_code", "sub_code", "robot_mode", "rbtEnableState",
                  "ft_sensor_active", "EmergencyStop")
        controller_status = ", ".join(
            f"{name}={getattr(state, name, 'unavailable')}" for name in fields
        )
        feedback_age = time.monotonic() - self._last_realtime_state_at
        return f"{drag_status}, {controller_status}, feedback_age_s={feedback_age:.3f}"

    def _wait_native_drag_state(self, expected):
        # An accepted ON RPC can precede the controller's drag-state switch.
        # Use elapsed time rather than four polls; retain the short OFF grace
        # period so stop failures still trigger the existing disable fallback.
        timeout_s = self._native_drag_start_confirm_timeout_s if expected else 0.4
        deadline = time.monotonic() + timeout_s
        while True:
            active = self._native_drag_state()
            if expected:
                if self._hardware_fault_latched or self._hardware_emergency_latched:
                    raise RuntimeError("FR5 native drag interrupted by a hardware fault.")
                if (time.monotonic() - self._last_realtime_state_at
                        > self._realtime_state_timeout_s):
                    raise RuntimeError("FR5 realtime feedback is stale during drag activation.")
                readiness_error = self._robot_motion_readiness_error(
                    expected_mode=1, require_enabled=False
                )
                if readiness_error is not None:
                    raise RuntimeError(readiness_error)
            remaining = deadline - time.monotonic()
            if active == expected and remaining >= 0.0:
                return True
            if remaining <= 0.0:
                return False
            time.sleep(min(0.1, remaining))

    def _stop_native_drag_best_effort(self, context, restore_force_reference=True):
        if not self._native_drag_active:
            if self._force_reference_custom_active and restore_force_reference:
                try:
                    self._set_drag_force_reference(False)
                except Exception as error:  # noqa: BLE001 - vendor exceptions vary.
                    self.get_logger().warning(
                        f"Force reference restore during {context} failed: {error}"
                    )
                    self._reset_command_proxy()
                    return -6
            return 0
        try:
            code = self._set_native_drag(False)
        except Exception as error:  # noqa: BLE001 - vendor exceptions vary.
            self.get_logger().warning(
                f"Native force drag stop during {context} failed: {error}"
            )
            self._reset_command_proxy()
            return -4
        if code == 0:
            try:
                if not self._wait_native_drag_state(False):
                    self.get_logger().warning(
                        f"Native force drag remained on during {context}."
                    )
                    return -5
            except Exception as error:  # noqa: BLE001 - vendor status errors vary.
                self.get_logger().warning(
                    f"Native force drag stop status during {context} failed: {error}"
                )
                self._reset_command_proxy()
                return -4
            self._native_drag_active = False
            if self._force_reference_custom_active and restore_force_reference:
                try:
                    self._set_drag_force_reference(False)
                except Exception as error:  # noqa: BLE001 - vendor exceptions vary.
                    self.get_logger().warning(
                        f"Force reference restore during {context} failed: {error}"
                    )
                    self._reset_command_proxy()
                    return -6
        else:
            self.get_logger().warning(
                f"Native force drag stop during {context} returned {code}."
            )
        return code

    def _disable_after_failed_native_stop(self, context):
        """Remove robot enable when controller drag-off cannot be confirmed."""
        self._hardware_emergency_latched = True
        self._hardware_fault_latched = True
        self._run_hardware_command("StopMotion")
        disable_code, _ = self._run_hardware_command("RobotEnable", 0)
        if disable_code == 0:
            self._native_drag_active = False
        self._publish_health(False)
        self.get_logger().error(
            f"Native force drag stop during {context} was unconfirmed; "
            f"FR5 RobotEnable(0) result: {disable_code}."
        )

    def _on_native_drag_start(self, _request, response):
        if getattr(self, "_hold_to_move", False):
            response.success = False
            response.message = "Use physical drag teaching in hold-to-move mode."
            return response
        if (not self._native_drag_active and
                int(getattr(self._robot.robot_state_pkg, "robot_state", 1)) == 4):
            response.success = False
            response.message = "PHYSICAL_TEACH_ACTIVE: exit the physical drag button before software drag."
            return response
        if self._native_drag_active:
            response.success = True
            response.message = "FR5 native force drag is already active."
            return response
        if (
            self._servo_enabled
            or self._return_active
            or self._auto_tension_active
            or self._hardware_fault_latched
            or self._hardware_emergency_latched
            or self._servo_cleanup_pending
            or self._latest_pose is None
            or self._latest_wrench is None
            or time.monotonic() - self._last_realtime_state_at
            > self._realtime_state_timeout_s
        ):
            response.success = False
            response.message = (
                "FR5 native force drag rejected because motion, feedback, or "
                "previous Cartesian servo cleanup is unavailable."
            )
            return response
        # Force-sensor-assisted drag is a controller-resident manual-mode
        # function. Do not force automatic mode merely to obtain the ordinary
        # rbtEnableState used by Cartesian servo motion: after emergency
        # recovery that made the SDK drag switch report ON while the brakes
        # remained effectively locked. Manual native drag owns its enable
        # transition internally, so validate every readiness condition except
        # the ordinary motion-enable bit.
        mode_error = self._select_motion_mode(1)
        if mode_error is not None:
            response.success = False
            response.message = "FR5 native force drag rejected: " + mode_error
            return response
        readiness_error = self._robot_motion_readiness_error(
            expected_mode=1, require_enabled=False
        )
        if readiness_error is not None:
            response.success = False
            response.message = "FR5 native force drag rejected: " + readiness_error
            return response
        # The raw stream can include the sensor/tool payload even after the
        # software slack tare. Its absolute magnitude is not evidence of a
        # user pull and must not block SDK drag activation (session 1789878276624).
        if not all(math.isfinite(float(value)) for value in self._latest_wrench):
            response.success = False
            response.message = "Native drag rejected: invalid force sensor data."
            return response
        try:
            # Never automatically re-arm drag after a controller error is
            # cleared; the operator must deliberately start a new session.
            auto_code = int(self._robot.SetForceSensorDragAutoFlag(0))
            if auto_code != 0:
                response.success = False
                response.message = (
                    "SetForceSensorDragAutoFlag failed: " + str(auto_code)
                )
                return response
            if self._native_drag_tool_xy_flip and not self._force_reference_custom_active:
                self._set_drag_force_reference(True)
            # A lost ON reply does not mean the controller stayed OFF. Reserve
            # ownership before the RPC so every failure must send/confirm OFF
            # before restoring the force frame or allowing another motion.
            self._last_native_drag_status = None
            self._native_drag_active = True
            self._twist = Twist()
            self._last_command_at = 0.0
            code = self._set_native_drag(True)
        except Exception as error:  # noqa: BLE001 - vendor exceptions vary.
            self.get_logger().error(f"Native force drag start failed: {error}")
            detail = (
                f"FR5 native force drag start failed: {error}; "
                f"{self._native_drag_diagnostics()}"
            )
            self._reset_command_proxy()
            if self._stop_native_drag_best_effort("failed drag start") != 0:
                self._disable_after_failed_native_stop("failed drag start")
            response.success = False
            response.message = detail
            return response
        if code != 0:
            detail = (
                f"EndForceDragControl start failed: {code}; "
                f"{self._native_drag_diagnostics()}"
            )
            if self._stop_native_drag_best_effort("rejected drag start") != 0:
                self._disable_after_failed_native_stop("rejected drag start")
            response.success = False
            response.message = detail
            return response
        try:
            if not self._wait_native_drag_state(True):
                raise RuntimeError(
                    "FR5 did not confirm native force drag activation within "
                    f"{self._native_drag_start_confirm_timeout_s:.2f} s"
                )
        except Exception as error:  # noqa: BLE001 - status RPC failures vary.
            detail = f"{error}; {self._native_drag_diagnostics()}"
            self.get_logger().error(f"Native force drag activation failed: {detail}")
            if self._stop_native_drag_best_effort("unconfirmed drag activation") != 0:
                self._disable_after_failed_native_stop("unconfirmed drag activation")
            response.success = False
            response.message = detail
            return response
        self._pretraction_pose = list(self._latest_pose)
        self._pretraction_joints = list(self._latest_joints or [])
        response.success = True
        response.message = "FR5 controller-resident force drag started."
        self.get_logger().info(
            "Native force drag active in manual mode. "
            f"rbtEnableState={int(self._robot.robot_state_pkg.rbtEnableState)}, "
            f"translational thresholds (N): {self._native_drag_threshold[:3]}."
        )
        return response

    def _on_native_drag_gate_stop(self, _request, response):
        # A 5 N gate crossing stops the native loop but keeps its verified
        # reference frame. A final stop/unload still restores base_link.
        code = Fr5DirectDriver._stop_native_drag_best_effort(
            self, "resultant force gate", restore_force_reference=False
        )
        self._twist = Twist()
        self._last_command_at = 0.0
        if code != 0:
            self._disable_after_failed_native_stop("resultant force gate")
        response.success = code == 0
        response.message = "Native drag force gate is off." if code == 0 else f"Drag gate stop failed: {code}"
        return response

    def _on_native_drag_stop(self, _request, response):
        if not self._native_drag_active and not self._force_reference_custom_active:
            response.success = True
            response.message = "FR5 native force drag is already stopped."
            return response
        code = self._stop_native_drag_best_effort("drag stop service")
        self._twist = Twist()
        self._last_command_at = 0.0
        if code != 0:
            self._disable_after_failed_native_stop("drag stop service")
        response.success = code == 0
        response.message = (
            "FR5 controller-resident force drag stopped."
            if code == 0
            else f"EndForceDragControl stop failed: {code}"
        )
        return response

    def _run_hardware_command(self, command, *args):
        """Run one bounded FR5 state command and keep later commands possible."""
        try:
            return int(getattr(self._robot, command)(*args)), ""
        except Exception as error:  # noqa: BLE001 - vendor exceptions vary.
            stage = getattr(getattr(self, "_command_transport", None), "stage", "unknown")
            self.get_logger().error(f"{command} failed: {error}; phase={stage}")
            self._reset_command_proxy()
            return None, str(error)

    def _robot_motion_readiness_error(self, expected_mode=None, require_enabled=True):
        """Check controller feedback, not just zero-valued RPC acknowledgements."""
        state = self._robot.robot_state_pkg
        if isinstance(state, type) or not hasattr(state, "frame_cnt"):
            return "FR5 realtime controller status is unavailable."
        if int(state.EmergencyStop) != 0:
            return "FR5 emergency stop input is still active."
        if require_enabled and int(state.rbtEnableState) != 1:
            return "FR5 robot enable did not become active."
        if int(state.ft_sensor_active) != 1:
            return "FR5 force sensor is not active."
        if int(state.main_code) != 0:
            return f"FR5 controller fault is still active: {state.main_code}/{state.sub_code}."
        if expected_mode is not None and int(state.robot_mode) != expected_mode:
            label = "manual" if expected_mode == 1 else "automatic"
            return f"FR5 did not enter {label} mode."
        return None

    def _select_motion_mode(self, mode, force=False):
        """Switch mode before starting native drag or Cartesian servo motion."""
        state = self._robot.robot_state_pkg
        if not force and hasattr(state, "robot_mode") and int(state.robot_mode) == mode:
            return None
        previous_frame = getattr(state, "frame_cnt", None)
        code, detail = self._run_hardware_command("Mode", mode)
        if code != 0:
            return f"Mode({mode}) failed: {code if code is not None else detail}."
        for _ in range(20):
            feedback = self._robot.robot_state_pkg
            if (getattr(feedback, "frame_cnt", None) != previous_frame
                    and int(feedback.robot_mode) == mode):
                return None
            time.sleep(0.05)
        return f"FR5 did not confirm Mode({mode}) from realtime feedback."

    def _restore_manual_after_hold_stop(self, allow_latched_fault=False):
        """Return control to the operator after a confirmed Cartesian stop."""
        stopped_at = time.monotonic()
        while time.monotonic() - stopped_at < 1.0:
            if self._hardware_emergency_latched or (
                self._hardware_fault_latched and not allow_latched_fault
            ):
                return False
            if allow_latched_fault and (self._servo_enabled or self._servo_cleanup_pending):
                return False
            feedback_at = self._last_realtime_state_at
            state = self._last_realtime_state
            if (state is not None and feedback_at >= stopped_at
                    and time.monotonic() - feedback_at <= self._command_timeout):
                if any(int(getattr(state, field, 0)) != 0 for field in (
                    "EmergencyStop", "main_code", "sub_code", "safety_stop0_state", "safety_stop1_state",
                    "collisionState",
                )):
                    return False
                if int(state.robot_mode) == 1:
                    return True  # Includes the operator already entering physical teach.
                if int(state.robot_state) == 1 and int(state.program_state) == 1:
                    if allow_latched_fault:
                        speeds = getattr(state, "actual_qd", ())
                        if (len(speeds) != 6
                                or not all(math.isfinite(speed) for speed in speeds)
                                or sum(math.radians(speed) ** 2 for speed in speeds) > 0.02 ** 2):
                            time.sleep(0.02)
                            continue
                    error = self._select_motion_mode(1)
                    if error is not None:
                        self.get_logger().warning(f"Servo stopped, but manual mode was not restored: {error}")
                    else:
                        self.get_logger().info("Hold servo stopped; FR5 returned to manual mode.")
                    return error is None
            time.sleep(0.02)
        self.get_logger().warning("Servo stopped; skipped manual handoff without fresh standstill feedback.")
        return False

    def _schedule_manual_retry(self):
        now = time.monotonic()
        self._manual_retry_delay_s = 2.0
        self._manual_retry_at = now + self._manual_retry_delay_s
        self._manual_retry_confirm_after = now
        Fr5DirectDriver._report_manual_handoff(self, 1)

    def _report_manual_handoff(self, status):
        publisher = getattr(self, "_manual_handoff_pub", None)
        if publisher is not None:
            publisher.publish(Int8(data=status))

    def _retry_manual_handoff(self, now):
        if self._servo_enabled or self._native_drag_active or self._return_active or self._auto_tension_active:
            return
        if self._hold_intent_direction != 0 or getattr(self, "_physical_teach_reported", False):
            return
        state = self._last_realtime_state
        feedback_at = self._last_realtime_state_at
        if (state is None or feedback_at <= self._manual_retry_confirm_after
                or now - feedback_at > self._command_timeout):
            return
        if any(int(getattr(state, field, 0)) != 0 for field in (
            "EmergencyStop", "main_code", "sub_code", "safety_stop0_state",
            "safety_stop1_state", "collisionState",
        )):
            return
        if int(state.robot_state) != 1 or int(state.program_state) != 1:
            return
        joints, tcp = state.actual_qd[:], state.actual_TCP_Speed[:]
        if (len(joints) != 6 or len(tcp) != 6 or not all(math.isfinite(v) for v in (*joints, *tcp))
                or math.hypot(*map(math.radians, joints)) > 0.02
                or math.hypot(*tcp[:3]) > 2.0 or math.hypot(*map(math.radians, tcp[3:])) > 0.02):
            return
        self._manual_retry_delay_s = min(self._manual_retry_delay_s * 2, 10.0)
        self._manual_retry_at = now + self._manual_retry_delay_s
        if self._servo_cleanup_pending:
            self._reset_command_proxy()
            if self._end_servo("scheduled manual handoff", attempts=1) == 0:
                # Use a new stationary frame after the actual stop acceptance.
                self._manual_retry_confirm_after = time.monotonic()
                self._manual_retry_at = self._manual_retry_confirm_after
            return
        error = self._select_motion_mode(1)
        if error is None:
            self._manual_retry_at = None
            Fr5DirectDriver._confirm_command_handoff(self)
            Fr5DirectDriver._report_manual_handoff(self, 2 if self._hardware_fault_latched else 0)
            self.get_logger().info("FR5 returned to manual mode after deferred handoff.")
        else:
            self.get_logger().warning(f"Deferred manual handoff: {error}")

    @staticmethod
    def _recovery_protection_clear(state):
        return all(getattr(state, field, None) == 0 for field in (
            "EmergencyStop", "main_code", "sub_code", "safety_stop0_state", "safety_stop1_state",
            "collisionState",
        ))

    def _confirm_command_handoff(self):
        if getattr(self, "_command_fault_at", None) is not None:
            self._command_handoff_at = time.monotonic()
            self._command_still_since = None

    def _try_command_link_recovery(self):
        fault_at = getattr(self, "_command_fault_at", None)
        if fault_at is None or self._command_handoff_at is None:
            return
        if self._recovery_blocked_at >= fault_at:
            self._command_fault_at = None
            return
        frame = self._recovery_frame
        now = time.monotonic()
        if (frame is None or frame[0] <= self._command_handoff_at
                or not 0.0 <= now - frame[0] <= self._command_timeout
                or self._hold_intent_direction != 0 or self._servo_enabled
                or self._servo_cleanup_pending or self._servo_stop_failed
                or self._native_drag_active or self._force_reference_custom_active
                or self._return_active or self._auto_tension_active
                or self._physical_teach_reported):
            self._command_still_since = None
            return
        _, state = frame
        joints, tcp = state.actual_qd[:], state.actual_TCP_Speed[:]
        if (not Fr5DirectDriver._recovery_protection_clear(state)
                or state.robot_mode != 1 or state.robot_state != 1 or state.program_state != 1
                or state.ft_sensor_active != 1
                or len(joints) != 6 or len(tcp) != 6
                or not all(math.isfinite(speed) for speed in (*joints, *tcp))
                or math.hypot(*map(math.radians, joints)) > 0.02
                or math.hypot(*tcp[:3]) > 2.0 or math.hypot(*map(math.radians, tcp[3:])) > 0.02):
            self._command_still_since = None
            return
        if self._command_still_since is None:
            self._command_still_since = frame[0]
        if frame[0] - self._command_still_since < 1.0 or self._recovery_blocked_at >= fault_at:
            return
        # Clear only the local latches raised by this TCP fault and its stop
        # sequence. The next deliberate press uses the normal enable path.
        self._command_fault_at = None
        self._hardware_emergency_latched = False
        self._hardware_fault_latched = False
        self._hold_input_armed = False
        self._publish_health(True)
        self._command_link_recovered_pub.publish(Empty())
        self.get_logger().info("FR5 command link recovered after confirmed servo stop and standstill.")

    def _ensure_enabled_for_motion(self, mode):
        """Enable only for a requested motion, never for passive manual recovery."""
        if getattr(self, "_workstation_power_off_latched", False):
            return "工作站关闭操作已锁定，禁止重新使能"
        if time.monotonic() - self._last_realtime_state_at > self._realtime_state_timeout_s:
            return "FR5 realtime feedback is stale."
        mode_error = self._select_motion_mode(mode)
        if mode_error is not None:
            return mode_error
        state = self._robot.robot_state_pkg
        if int(state.EmergencyStop) != 0 or int(state.main_code) != 0:
            return "FR5 emergency stop or controller fault is still active."
        if int(state.rbtEnableState) != 1:
            previous_frame = state.frame_cnt
            code, detail = self._run_hardware_command("RobotEnable", 1)
            if code != 0:
                return f"RobotEnable(1) failed: {code if code is not None else detail}."
            for _ in range(20):
                state = self._robot.robot_state_pkg
                if state.frame_cnt != previous_frame and int(state.rbtEnableState) == 1:
                    break
                time.sleep(0.05)
        return self._robot_motion_readiness_error(expected_mode=mode)

    def _workstation_power_frame_error(self, frame):
        if frame is None or not 0 <= time.monotonic() - frame[0] <= 0.25:
            return "实时反馈缺失或过期"
        _, state = frame
        if getattr(state, "frame_head", None) != 0x5A5A:
            return "控制柜反馈帧无效"
        if not Fr5DirectDriver._recovery_protection_clear(state):
            return "控制柜保护状态异常或未知，请检查急停、安全输入和故障码"
        if getattr(state, "ft_sensor_active", None) != 1:
            return "力传感器未激活或状态未知"
        if getattr(state, "rbtEnableState", None) not in (0, 1):
            return "控制柜使能状态未知"
        if getattr(state, "robot_mode", None) not in (0, 1):
            return "控制柜运行模式未知"
        if getattr(state, "robot_state", None) != 1 or getattr(state, "program_state", None) != 1:
            return "机械臂或控制柜程序未确认停止"
        if (not getattr(self, "_healthy", False)
                or any(getattr(self, n, False) for n in (
                    "_hardware_fault_latched", "_hardware_emergency_latched",
                    "_servo_enabled", "_servo_cleanup_pending", "_servo_stop_failed",
                    "_native_drag_active", "_force_reference_custom_active",
                    "_return_active", "_auto_tension_active", "_physical_teach_reported",
                    "_teach_drag_seen", "_motion_recovery_active", "_fault_manual_handoff_pending",
                ))
                or getattr(self, "_manual_retry_at", None) is not None
                or getattr(self, "_hold_intent_direction", None) != 0):
            return "仍有运动、示教或未确认的停止/故障状态"
        joints, tcp = getattr(state, "actual_qd", ()), getattr(state, "actual_TCP_Speed", ())
        if (len(joints) != 6 or len(tcp) != 6
                or not all(math.isfinite(v) for v in (*joints, *tcp))
                or math.hypot(*map(math.radians, joints)) > 0.02
                or math.hypot(*tcp[:3]) > 2.0
                or math.hypot(*map(math.radians, tcp[3:])) > 0.02):
            return "关节或末端未停稳"
        return None

    def _shutdown_confirmation_error(self, confirmed_at_ns):
        now_ns = time.monotonic_ns()
        if type(confirmed_at_ns) is not int or not 0 <= now_ns - confirmed_at_ns <= 12_000_000_000:
            return "本次无载确认已超时或不可用，未发送下使能请求"
        return None

    def _record_shutdown_force(self, residual, supported):
        now_ns = time.monotonic_ns()
        checked_at, bad_at = getattr(self, "_shutdown_force_check", (0, 0))
        # Mark any observed excess load, unsupported compensation or
        # interruption. A later low reading cannot revive an old consent.
        if (checked_at and now_ns - checked_at > 250_000_000
                or not supported or len(residual) != 3
                or not all(math.isfinite(v) for v in residual)
                or math.hypot(*residual) > 1.0
                or getattr(self, "_force_reference_custom_active", False)):
            bad_at = now_ns
        self._shutdown_force_check = (now_ns, bad_at)

    def _power_standstill_error(self, initial, initial_mode):
        # Independent feedback thread supplies fresh frames while this service
        # holds the single SDK command executor. No new motion starts here.
        began = time.monotonic()
        first_at = None
        while time.monotonic()-began < 1.5:
            frame = self._recovery_frame
            error = Fr5DirectDriver._workstation_power_frame_error(self, frame)
            if error or frame[1].robot_mode != initial_mode or int(frame[1].rbtEnableState) != initial:
                return error or "运行模式或使能状态发生变化"
            first_at = frame[0] if first_at is None else first_at
            if frame[0]-first_at >= 0.30:
                break
            time.sleep(0.02)
        else:
            return "未获得连续停稳反馈"
        try:
            native_clear = not self._native_drag_state() and int(self._last_native_drag_status[2]) == 0
        except Exception:
            native_clear = False
        frame = self._recovery_frame
        error = Fr5DirectDriver._workstation_power_frame_error(self, frame)
        if (not native_clear or error or frame[1].robot_mode != initial_mode
                or int(frame[1].rbtEnableState) != initial):
            return error or "原生拖拽、运行模式或使能状态未确认"
        return None

    def _workstation_power_transition(self, response, target, confirmed_at_ns=None):
        response.success = False
        if target == 0:
            error = Fr5DirectDriver._shutdown_confirmation_error(self, confirmed_at_ns)
            if error:
                response.message = "POWER_NOT_SAFE: " + error
                return response
        if not getattr(self, "_hold_to_move", False) or (
                target == 1 and getattr(self, "_workstation_power_off_latched", False)):
            response.message = "POWER_NOT_SAFE: 非正式控制栈或关闭使能操作已锁定"
            return response
        frame = self._recovery_frame
        error = Fr5DirectDriver._workstation_power_frame_error(self, frame)
        if error:
            response.message = "POWER_NOT_SAFE: " + error
            return response
        initial = int(frame[1].rbtEnableState)
        initial_mode = frame[1].robot_mode
        if target == 0:
            error = Fr5DirectDriver._shutdown_confirmation_error(self, confirmed_at_ns)
            if error:
                response.message = "POWER_NOT_SAFE: " + error
                return response
        # The page confirmation is the explicit operator no-load consent.
        # Power state transitions do not depend on pose-force calibration.
        error = Fr5DirectDriver._power_standstill_error(self, initial, initial_mode)
        if not error and target == 0:
            error = Fr5DirectDriver._shutdown_confirmation_error(self, confirmed_at_ns)
        if error:
            response.message = "POWER_NOT_SAFE: " + error
            return response
        if target == 0:
            # Prevent a delayed activation from undoing a close operation.
            self._workstation_power_off_latched = True
            self._hold_input_armed = False
        pending = getattr(self, "_enable_pending_since", None) is not None
        if pending and target:
            return Fr5DirectDriver._on_workstation_power_status(self, None, response)
        # A pending enable must be superseded by an explicit disable on close.
        if initial == target and not pending:
            response.success = True
            response.message = "机械臂已上使能，保持" if target else "机械臂已下使能"
            return response
        code, detail = self._run_hardware_command("RobotEnable", target)
        after = time.monotonic()
        if code != 0:
            self._workstation_power_off_latched = True
            response.message = f"POWER_COMMAND_UNCONFIRMED: 使能请求未确认 ({code if code is not None else detail})"
            return response
        if target:
            self._enable_pending_since = after
        # Yield the executor to stop and shutdown services if enabling is slow.
        while time.monotonic() - after < 1.5:
            frame = self._recovery_frame
            error = Fr5DirectDriver._workstation_power_frame_error(self, frame)
            if error:
                self._workstation_power_off_latched = True
                response.message = "POWER_COMMAND_UNCONFIRMED: " + error
                return response
            if frame[0] > after and int(frame[1].rbtEnableState) == target:
                self._enable_pending_since = None
                response.success = True
                response.message = "机械臂已上使能" if target else "机械臂已下使能"
                return response
            time.sleep(0.02)
        if target:
            return Fr5DirectDriver._on_workstation_power_status(self, None, response)
        self._workstation_power_off_latched = True
        response.message = "POWER_COMMAND_UNCONFIRMED: 控制柜新反馈未确认目标使能状态"
        return response

    def _on_workstation_power_status(self, _request, response):
        """Read-only confirmation of a previously acknowledged enable command."""
        response.success = False
        after = getattr(self, "_enable_pending_since", None)
        if after is None or self._workstation_power_off_latched:
            response.message = "POWER_NOT_SAFE: 没有待确认的上使能请求"
            return response
        frame = self._recovery_frame
        error = Fr5DirectDriver._workstation_power_frame_error(self, frame)
        if error:
            self._workstation_power_off_latched = True
            response.message = "POWER_COMMAND_UNCONFIRMED: " + error
        elif frame[0] > after and int(frame[1].rbtEnableState) == 1:
            self._enable_pending_since = None
            response.success = True
            response.message = "机械臂已上使能"
        else:
            response.message = "POWER_ENABLE_PENDING"
        return response

    def _on_workstation_power_on(self, _request, response):
        return Fr5DirectDriver._workstation_power_transition(self, response, 1)

    def _on_workstation_power_off(self, request, response):
        if getattr(request, "operator_confirmed_unloaded", False) is not True:
            response.success = False
            response.message = "POWER_NOT_SAFE: 未收到操作者实体无载确认"
            return response
        return Fr5DirectDriver._workstation_power_transition(
            self, response, 0, confirmed_at_ns=request.confirmed_at_monotonic_ns,
        )

    def _on_hardware_emergency_stop(self, _request, response):
        # Latch locally before the first RPC so no later controller request can
        # restart motion while the hardware stop sequence is still executing.
        self._command_fault_at = None
        self._hardware_emergency_latched = True
        self._manual_retry_at = None
        self._fault_manual_handoff_pending = False
        Fr5DirectDriver._report_manual_handoff(self, 0)
        self._twist = Twist()
        self._traction_mode = TractionCommand.DISABLED
        self._return_active = False
        self._return_target_pose = None
        self._auto_tension_active = False

        results = []
        for command, args in (
            ("StopMotion", ()),
            ("RobotEnable", (0,)),
            ("Mode", (1,)),
        ):
            code, detail = self._run_hardware_command(command, *args)
            results.append((command, code, detail))
        # Stop/disable first; a slow native-drag RPC must never delay the
        # physical emergency response. Then clear the controller drag mode.
        self._stop_native_drag_best_effort("hardware emergency stop")
        self._servo_enabled = False

        disable_code = next(code for name, code, _ in results if name == "RobotEnable")
        if disable_code == 0:
            # A hardware-disabled robot cannot remain physically in drag mode.
            # Clear a stale local flag even if the preceding drag-stop RPC was
            # the command that timed out, otherwise recovery would be blocked.
            self._native_drag_active = False
            warnings = [
                f"{name}={code if code is not None else detail}"
                for name, code, detail in results
                if code != 0
            ]
            response.success = True
            response.message = "FR5 motion stopped and robot power enable disabled."
            if warnings:
                response.message += " Additional results: " + ", ".join(warnings)
            return response

        response.success = False
        response.message = "FR5 emergency stop could not confirm RobotEnable(0): " + ", ".join(
            f"{name}={code if code is not None else detail}"
            for name, code, detail in results
        )
        return response

    def _on_auto_recovery_check(self, _request, response):
        """Read cached status only. Never reset, enable, change mode or move."""
        response.success = False
        response.message = "自动恢复条件未满足，请人工检查设备"
        if (self._hardware_fault_latched or self._hardware_emergency_latched
                or self._servo_enabled or self._servo_cleanup_pending
                or self._native_drag_active or self._force_reference_custom_active
                or self._return_active or self._auto_tension_active
                or time.monotonic() - self._last_realtime_state_at > self._realtime_state_timeout_s):
            return response
        if self._robot_motion_readiness_error(require_enabled=False) is not None:
            return response
        state = self._robot.robot_state_pkg
        if any(int(getattr(state, field, 0)) != 0 for field in (
            "sub_code", "safety_stop0_state", "safety_stop1_state", "collisionState"
        )) or int(getattr(state, "robot_state", 1)) != 1:
            return response
        speeds = self._latest_joint_speeds
        if (speeds is None or len(speeds) != 6
                or not all(math.isfinite(float(value)) for value in speeds)
                or sum(math.radians(float(value)) ** 2 for value in speeds) > 0.02 ** 2):
            return response
        response.success = True
        response.message = "实时反馈健康、机械臂停止且无硬件保护；可仅复位软件通信故障"
        return response

    def _on_hardware_emergency_recover(self, _request, response):
        if getattr(self, "_workstation_power_off_latched", False):
            response.success = False
            response.message = "工作站关闭操作已锁定，请检查控制柜状态"
            return response
        self._command_fault_at = None
        if self._native_drag_active or self._force_reference_custom_active:
            code = self._stop_native_drag_best_effort("hardware recovery")
            if code != 0:
                response.success = False
                response.message = "FR5 emergency recovery could not stop native drag."
                return response
        if (
            self._servo_enabled
            or self._return_active
            or self._auto_tension_active
        ):
            response.success = False
            response.message = "FR5 emergency recovery rejected while motion is active."
            return response

        response.success = False
        reset_code, reset_detail = self._run_hardware_command("ResetAllError")
        if reset_code != 0:
            response.message = (
                f"FR5 控制柜命令通道（20003）未确认复位：{reset_detail}。"
                if reset_code is None
                else f"FR5 控制柜拒绝复位，返回码 {reset_code}。"
            )
            if self._servo_cleanup_pending:
                response.message += "上一次伺服停止仍未确认。"
            return response

        # An interrupted ServoMoveStart session must be closed before the
        # recovery can re-enable the robot.
        if self._servo_cleanup_pending and self._end_servo("hardware emergency recovery") != 0:
            disable_code, _ = self._run_hardware_command("RobotEnable", 0)
            self._run_hardware_command("Mode", 1)
            response.message = "FR5 未确认上一段伺服已结束，恢复中止。"
            if disable_code != 0:
                response.message += "下使能也未确认。"
            return response

        mode_code, mode_detail = self._run_hardware_command("Mode", 0)
        if mode_code == 0:
            enable_code, enable_detail = self._run_hardware_command("RobotEnable", 1)
        else:
            enable_code, enable_detail = None, "未执行"
        if enable_code == 0:
            state = self._robot.robot_state_pkg
            if hasattr(state, "ft_sensor_active") and int(state.ft_sensor_active) != 1:
                sensor_code, sensor_detail = self._run_hardware_command("FT_Activate", 1)
                if sensor_code != 0:
                    self._run_hardware_command("RobotEnable", 0)
                    self._run_hardware_command("Mode", 1)
                    response.success = False
                    response.message = (
                        "FR5 emergency recovery could not reactivate the force "
                        f"sensor: {sensor_code if sensor_code is not None else sensor_detail}."
                    )
                    return response
            # Green manual mode does not imply motor enable. With a teach
            # pendant, the physical three-position switch can leave the arm
            # disabled until the next deliberate motion request.
            mode_error = self._select_motion_mode(1, force=True)
            if mode_error is not None:
                self._run_hardware_command("RobotEnable", 0)
                response.success = False
                response.message = "FR5 emergency recovery incomplete: " + mode_error
                return response
            readiness_error = None
            for _ in range(20):
                readiness_error = self._robot_motion_readiness_error(
                    expected_mode=1, require_enabled=False
                )
                if readiness_error is None:
                    break
                time.sleep(0.05)
            if readiness_error is not None:
                self._run_hardware_command("RobotEnable", 0)
                response.success = False
                response.message = "FR5 emergency recovery incomplete: " + readiness_error
                return response
            self._hardware_emergency_latched = False
            self._hardware_fault_latched = False
            self._manual_retry_at = None
            Fr5DirectDriver._report_manual_handoff(self, 0)
            self._publish_health(True)
            response.success = True
            response.message = "FR5 errors cleared; manual mode ready for setup."
            return response

        self._run_hardware_command("RobotEnable", 0)
        self._run_hardware_command("Mode", 1)
        response.success = False
        response.message = (
            f"FR5 emergency recovery failed: Mode={mode_code if mode_code is not None else mode_detail}, "
            f"RobotEnable={enable_code if enable_code is not None else enable_detail}"
        )
        return response

    def _on_set_zero(self, _request, response):
        now = time.monotonic()
        busy = (
            self._servo_enabled
            or self._servo_cleanup_pending
            or self._native_drag_active
            or self._return_active
            or self._auto_tension_active
            or self._traction_mode != TractionCommand.DISABLED
        )
        feedback_stale = (
            self._latest_pose is None
            or self._latest_joint_speeds is None
            or now - self._last_realtime_state_at > self._realtime_state_timeout_s
        )
        moving = self._latest_joint_speeds is not None and any(
            abs(float(speed)) > 0.5 for speed in self._latest_joint_speeds
        )
        if busy or feedback_stale or moving:
            response.success = False
            response.message = (
                "Zero-pose update rejected: FR5 must be idle, stationary and reporting fresh data."
            )
            return response
        if self._hardware_fault_latched or self._hardware_emergency_latched:
            response.success = False
            response.message = "Zero-pose update rejected: clear the FR5 fault first."
            return response
        pose = [float(value) for value in self._latest_pose]
        try:
            self._save_zero_pose(pose)
        except OSError as error:
            response.success = False
            response.message = f"Zero-pose update failed: {error}"
            return response
        self._zero_pose = pose
        response.success = True
        response.message = "Current FR5 pose saved as the persistent return-zero pose."
        return response

    def _load_zero_pose(self):
        try:
            payload = json.loads(self._zero_pose_file.read_text(encoding="utf-8"))
            pose = payload.get("pose_mm_deg")
            if len(pose) != 6 or not all(math.isfinite(float(value)) for value in pose):
                raise ValueError("pose_mm_deg must contain six finite values")
            self.get_logger().info(f"Loaded persistent zero pose from {self._zero_pose_file}.")
            return [float(value) for value in pose]
        except FileNotFoundError:
            return list(self._fixed_zero_pose)
        except (AttributeError, OSError, ValueError, TypeError, json.JSONDecodeError) as error:
            self.get_logger().warning(
                f"Ignoring invalid persistent zero pose {self._zero_pose_file}: {error}"
            )
            return list(self._fixed_zero_pose)

    def _save_zero_pose(self, pose):
        self._zero_pose_file.parent.mkdir(parents=True, exist_ok=True)
        temporary = self._zero_pose_file.with_suffix(".tmp")
        payload = {"version": 1, "pose_mm_deg": pose, "saved_at_unix_s": time.time()}
        temporary.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
        )
        os.replace(temporary, self._zero_pose_file)

    def _on_slack_calibration(self, message):
        if not message.data:
            return
        if (
            self._servo_enabled
            or self._native_drag_active
            or self._hardware_fault_latched
            or self._hardware_emergency_latched
        ):
            self.get_logger().warning(
                "Slack calibration ignored because FR5 motion or feedback is active."
            )
            return
        # Calibration only updates the manager's force baseline.
        self.get_logger().info("Slack force calibration received.")

    def _on_return_zero(self, _request, response):
        return self._start_return_to_pose(
            response,
            self._zero_pose,
            "stored slack zero",
        )

    def _on_return_pretraction(self, _request, response):
        return self._start_return_to_pose(
            response,
            self._pretraction_pose,
            "pre-traction pose",
        )

    def _start_return_to_pose(self, response, target_pose, label):
        if getattr(self, "_hold_to_move", False):
            response.success = False
            response.message = "Position return is unavailable in hold-to-move mode."
            return response
        if target_pose is None:
            response.success = False
            response.message = f"Return rejected: {label} is not stored."
            return response
        if self._servo_enabled or self._servo_cleanup_pending or self._native_drag_active:
            response.success = False
            response.message = "Return rejected: servo motion is busy."
            return response
        if (
            self._latest_pose is None
            or self._hardware_fault_latched
            or self._hardware_emergency_latched
        ):
            response.success = False
            response.message = "Return rejected: FR5 feedback is unavailable."
            return response
        distance_mm = math.sqrt(
            sum((target_pose[i] - self._latest_pose[i]) ** 2 for i in range(3))
        )
        mode_error = self._ensure_enabled_for_motion(0)
        if mode_error is not None:
            response.success = False
            response.message = "Return rejected: " + mode_error
            return response
        try:
            code = self._robot.ServoMoveStart()
        except Exception as error:  # noqa: BLE001 - always return a ROS response.
            self.get_logger().error(f"Return ServoMoveStart failed: {error}")
            self._reset_command_proxy()
            response.success = False
            response.message = "Return rejected: FR5 command connection timed out."
            return response
        if code != 0:
            response.success = False
            response.message = f"ServoMoveStart failed: {code}."
            return response
        self._servo_enabled = True
        self._servo_cleanup_pending = True
        self._last_motion_at = time.monotonic()
        self._next_motion_at = self._last_motion_at
        self._return_active = True
        self._return_started_at = time.monotonic()
        self._return_start_pose = list(self._latest_pose)
        self._return_target_pose = list(target_pose)
        # Quintic minimum-jerk position profile. 1.875 and 5.774 are the peak
        # first/second derivatives of 10s^3-15s^4+6s^5 on [0, 1].
        speed_limited_duration = 1.875 * distance_mm / self._return_speed_mm_s
        acceleration_limited_duration = math.sqrt(
            5.774 * distance_mm / self._return_acceleration_mm_s2
        )
        self._return_duration_s = max(
            0.10, speed_limited_duration, acceleration_limited_duration
        )
        response.success = True
        response.message = f"Position return to the {label} has started."
        return response

    def _on_auto_tension(self, _request, response):
        return self._start_auto_tension(
            response, 2, "Tool Z-", [0.0, 0.0, -0.02, 0.0, 0.0, 0.0]
        )

    def _on_auto_tension_tool_y(self, _request, response):
        return self._start_auto_tension(
            response, 2, "Tool Y-", [0.0, -0.02, 0.0, 0.0, 0.0, 0.0]
        )

    def _on_auto_tension_base(self, _request, response):
        return self._start_auto_tension(
            response, 1, "Base Z-", [0.0, 0.0, -0.02, 0.0, 0.0, 0.0]
        )

    def _start_auto_tension(self, response, mode, label, increment):
        if getattr(self, "_hold_to_move", False):
            response.success = False
            response.message = "Diagnostic tension motion is unavailable in hold-to-move mode."
            return response
        # Read the limit at each operation. ROS2 parameter updates are valid
        # at runtime; using only the constructor cache made a successful
        # parameter change appear ineffective to the operator.
        current_limit = float(self.get_parameter("tension_search_max_mm").value)
        if not math.isfinite(current_limit) or current_limit <= 0.0:
            response.success = False
            response.message = "Auto tension rejected: tension_search_max_mm is invalid."
            return response
        self._tension_search_max_mm = current_limit
        if (
            self._servo_enabled
            or self._servo_cleanup_pending
            or self._native_drag_active
            or self._hardware_fault_latched
            or self._hardware_emergency_latched
            or self._latest_pose is None
            or self._latest_wrench is None
        ):
            response.success = False
            response.message = "Auto tension rejected: servo is busy or feedback is stale."
            return response
        mode_error = self._ensure_enabled_for_motion(0)
        if mode_error is not None:
            response.success = False
            response.message = "Auto tension rejected: " + mode_error
            return response
        try:
            code = self._robot.ServoMoveStart()
        except Exception as error:  # noqa: BLE001 - always return a ROS response.
            self.get_logger().error(f"Auto-tension ServoMoveStart failed: {error}")
            self._reset_command_proxy()
            response.success = False
            response.message = "Auto tension rejected: FR5 command connection timed out."
            return response
        if code != 0:
            response.success = False
            response.message = f"ServoMoveStart failed: {code}."
            return response
        self._servo_enabled = True
        self._servo_cleanup_pending = True
        self._last_motion_at = time.monotonic()
        self._next_motion_at = self._last_motion_at
        self._auto_tension_active = True
        self._auto_tension_baseline = list(self._latest_wrench)
        self._auto_tension_start_pose = list(self._latest_pose)
        self._auto_tension_since = None
        self._auto_tension_mode = mode
        self._auto_tension_label = label
        self._auto_tension_increment = increment
        response.success = True
        response.message = (
            f"Bounded {label} tension search started: 2 mm/s, "
            f"{self._tension_search_max_mm:.0f} mm maximum."
        )
        return response

    def _publish_feedback(self, stamp, joints, speeds, wrench, pose, tcp_speed):
        joint_message = JointState()
        joint_message.header.stamp = stamp
        joint_message.name = [f"j{i}" for i in range(1, 7)]
        joint_message.position = [math.radians(value) for value in joints]
        joint_message.velocity = [math.radians(value) for value in speeds]
        self._joint_pub.publish(joint_message)

        wrench_message = WrenchStamped()
        wrench_message.header.stamp = stamp
        wrench_message.header.frame_id = "base_link"
        (
            wrench_message.wrench.force.x,
            wrench_message.wrench.force.y,
            wrench_message.wrench.force.z,
        ) = wrench[:3]
        (
            wrench_message.wrench.torque.x,
            wrench_message.wrench.torque.y,
            wrench_message.wrench.torque.z,
        ) = wrench[3:]
        self._wrench_pub.publish(wrench_message)

        ee_message = PoseTwist()
        ee_message.header.stamp = stamp
        ee_message.header.frame_id = "base_link"
        ee_message.pose.position.x = pose[0] / 1000.0
        ee_message.pose.position.y = pose[1] / 1000.0
        ee_message.pose.position.z = pose[2] / 1000.0
        quaternion = _quaternion_from_rpy_degrees(*pose[3:])
        ee_message.pose.orientation.x, ee_message.pose.orientation.y = quaternion[:2]
        ee_message.pose.orientation.z, ee_message.pose.orientation.w = quaternion[2:]
        model = getattr(self, "_pose_wrench_model", None)
        residual, supported = (), False
        if model is not None and all(map(math.isfinite, pose)):
            zero, supported = model.estimate(tuple(value / 1000 for value in pose[:3]), quaternion)
            residual = [measured - baseline for measured, baseline in zip(wrench[:3], zero)]
            force = Vector3(x=residual[0], y=residual[1], z=residual[2])
            corrected = WrenchStamped(
                header=wrench_message.header, wrench=Wrench(force=force, torque=wrench_message.wrench.torque)
            )
            self._pose_wrench_pub.publish(self._pose_wrench_message_type(wrench=corrected, supported=supported))
        Fr5DirectDriver._record_shutdown_force(self, residual, supported)
        if tcp_speed is not None:
            linear = ee_message.twist.linear
            angular = ee_message.twist.angular
            linear.x, linear.y, linear.z = [speed / 1000.0 for speed in tcp_speed[:3]]
            angular.x, angular.y, angular.z = [math.radians(speed) for speed in tcp_speed[3:]]
        self._ee_pub.publish(ee_message)

    def _read_realtime_state(self, now):
        """
        Read one coherent snapshot from the SDK's realtime state stream.

        The individual GetActual* XML-RPC queries are not suitable for the
        force loop: GetActualJointPosDegree can block for about a second while
        ServoCart is active.  The SDK already receives all required values in
        its realtime port 20004 packet, so use that single packet instead.
        """
        state = self._robot.robot_state_pkg
        available = not isinstance(state, type) and hasattr(state, "frame_cnt")
        if not self._hold_to_move and not available:
            raise RuntimeError("FR5 realtime state packet is not available")
        previous = self._last_realtime_state
        if self._hold_to_move and available:
            # Reject invalid or repeated packets. A stalled counter must not
            # refresh the independent motion-feedback watchdog.
            available = getattr(state, "frame_head", None) == 0x5A5A and (
                previous is None or state.frame_cnt != previous.frame_cnt
            )
        if not available or state is previous:
            since = self._last_realtime_state_at if previous is not None else self._feedback_started_at
            if now - since > self._realtime_state_timeout_s:
                raise _RealtimeStateStale("FR5 realtime state stream is stale")
            return None
        joints = [state.jt_cur_pos[index] for index in range(6)]
        pose = [state.tl_cur_pos[index] for index in range(6)]
        speeds = [state.actual_qd[index] for index in range(6)]
        wrench = [state.ft_sensor_data[index] for index in range(6)]
        tcp_speed = None
        if self._hold_to_move:
            tcp_speed = state.actual_TCP_Speed[:]
            if len(tcp_speed) != 6 or not all(math.isfinite(speed) for speed in tcp_speed):
                raise RuntimeError("FR5 realtime TCP velocity feedback is invalid")
        if self._force_reference_custom_active:
            wrench = _custom_drag_wrench_to_base(wrench, pose)
        self._last_realtime_state = state
        self._last_realtime_state_at = now
        self._observe_teach_drag_state(state, wrench)
        return joints, pose, speeds, wrench, tcp_speed

    def _report_physical_teach(self, active):
        if getattr(self, "_physical_teach_reported", None) == active:
            return
        self._physical_teach_reported = active
        publisher = getattr(self, "_physical_teach_pub", None)
        if publisher is not None:
            publisher.publish(Bool(data=active))

    def _query_physical_teach(self):
        # Native force drag can also report state 4. IsInDragTeach reads the
        # physical teach switch, independently of EndForceDragControl state.
        # A separate bounded read connection never replaces the command proxy
        # or opens a second SDK realtime-state owner.
        with xmlrpc.client.ServerProxy(
            f"http://{self._robot_ip}:20003", transport=_TimeoutTransport(0.2)
        ) as observer:
            result = observer.IsInDragTeach()
        if (not isinstance(result, (tuple, list)) or len(result) < 2
                or int(result[0]) != 0 or int(result[1]) not in (0, 1)):
            raise RuntimeError(f"Invalid physical teach-switch status: {result}")
        return bool(int(result[1]))

    def _poll_ambiguous_physical_teach(self, now):
        # A manual state-4 frame can follow an automatic servo state-4 frame
        # with no intervening idle frame to clear the trailing-frame mask.
        need_probe = self._native_drag_active or getattr(self, "_teach_drag_ignore_until_clear", False)
        if not need_probe or getattr(self, "_teach_drag_seen", False):
            return
        state = self._robot.robot_state_pkg
        if (int(getattr(state, "robot_state", 1)) != 4 or int(state.robot_mode) != 1
                or now - self._last_realtime_state_at > self._realtime_state_timeout_s
                or int(state.EmergencyStop) != 0 or int(state.main_code) != 0
                or self._hardware_fault_latched or self._hardware_emergency_latched):
            return
        if now - getattr(self, "_last_teach_probe_at", 0.0) < 0.1:
            return
        self._last_teach_probe_at = now
        try:
            physical = self._query_physical_teach()
            self._teach_probe_warned = False
        except Exception as error:  # noqa: BLE001 - an unconfirmed switch must never tare.
            if not getattr(self, "_teach_probe_warned", False):
                self.get_logger().warning(f"Physical teach-switch observation deferred: {error}")
                self._teach_probe_warned = True
            return
        if physical:
            self._native_physical_teach_confirmed = self._native_drag_active
            self._teach_drag_ignore_until_clear = False
            self._teach_drag_seen = True
            self._teach_drag_motion_blocked = True
            self._twist = Twist()
            self._last_command_at = 0.0
            Fr5DirectDriver._report_physical_teach(self, True)

    def _observe_teach_drag_state(self, state, wrench):
        # State 4 is SDK drag-teach, not the manual/automatic mode bit.
        # Native force-drag and its trailing state packets must not tare.
        motion_state = getattr(state, "robot_state", None)
        if motion_state is None:
            return
        manual_teach = int(motion_state) == 4 and int(state.robot_mode) == 1
        # Cartesian control runs in automatic mode. A real switch to manual
        # drag-teach must still be observed even before its servo flag clears.
        confirmed_physical = getattr(self, "_native_physical_teach_confirmed", False)
        if (self._native_drag_active and not confirmed_physical) or (
            self._servo_enabled and not manual_teach and not self._teach_drag_seen
        ):
            self._teach_drag_seen = False
            self._teach_drag_ignore_until_clear = int(motion_state) == 4
            Fr5DirectDriver._report_physical_teach(self, False)
            return
        if self._teach_drag_ignore_until_clear:
            if int(motion_state) != 4:
                self._teach_drag_ignore_until_clear = False
            return
        healthy = (int(state.EmergencyStop) == 0 and int(state.main_code) == 0
                   and int(state.ft_sensor_active) == 1
                   and not self._hardware_fault_latched and not self._hardware_emergency_latched)
        if not healthy:
            self._teach_drag_seen = False
            self._native_physical_teach_confirmed = False
            Fr5DirectDriver._report_physical_teach(self, False)
            return
        if manual_teach:
            self._teach_drag_seen = True
            self._teach_drag_motion_blocked = True
            self._twist = Twist()
            self._last_command_at = 0.0
            Fr5DirectDriver._report_physical_teach(self, True)
        elif int(motion_state) != 4 and self._teach_drag_seen:
            # Exiting can first report running/paused while the arm settles.
            # The manager waits for fresh stationary feedback before taring.
            if not all(math.isfinite(float(value)) for value in wrench[:3]):
                return
            self._teach_drag_seen = False
            self._native_physical_teach_confirmed = False
            event = WrenchStamped()
            event.header.stamp = self.get_clock().now().to_msg()
            event.header.frame_id = "base_link"
            event.wrench.force.x, event.wrench.force.y, event.wrench.force.z = wrench[:3]
            Fr5DirectDriver._report_physical_teach(self, False)
            self._teach_drag_exit_pub.publish(event)
            self.get_logger().info(
                "Physical drag-teach exited; requesting a fresh direction."
                if getattr(self, "_hold_to_move", False)
                else "Physical drag-teach exited; requested a fresh force baseline."
            )
        elif int(motion_state) == 1:
            Fr5DirectDriver._report_physical_teach(self, False)

    def _servo_cart(self, mode, desc_pos):
        # The FR5 XML-RPC parser does not accept denormal floating-point
        # values serialized in scientific notation.  A velocity command that
        # is already far below the robot's resolution has no physical effect,
        # so transmit it as an exact zero instead of allowing a long
        # deceleration tail to become e-318 and fault the controller.
        if len(desc_pos) != 6:
            raise ValueError("ServoCart desc_pos must contain six values")
        sanitized_desc_pos = []
        for value in desc_pos:
            value = float(value)
            if not math.isfinite(value):
                raise ValueError("ServoCart desc_pos must contain finite values")
            sanitized_desc_pos.append(0.0 if abs(value) < 1e-9 else value)
        started_at = time.monotonic()
        # cmdT is the execution duration understood by the FR5 controller,
        # not merely metadata. Keep it equal to the host send period so the
        # controller does not finish an 8 ms move and sit idle while waiting
        # for a later command (the former source of assisted-drag stepping).
        try:
            code = self._robot.ServoCart(
                mode, sanitized_desc_pos, cmdT=self._motion_period_s
            )
        except (OSError, xmlrpc.client.ProtocolError) as error:
            failed_at = time.monotonic()
            elapsed = failed_at - started_at
            feedback_at = getattr(self, "_last_realtime_state_at", 0.0)
            feedback_age = f"{failed_at - feedback_at:.3f} s" if feedback_at else "unavailable"
            stage = getattr(getattr(self, "_command_transport", None), "stage", "unknown")
            self._reset_command_proxy()
            failure = (
                _ServoConnectTimeout if stage == "TCP connect" and isinstance(error, TimeoutError)
                else RuntimeError
            )
            raise failure(
                f"FR5 ServoCart mode {mode} through port 20003 failed after "
                f"{elapsed:.3f} s: {error}; phase={stage}; realtime port 20004 feedback age: {feedback_age}; "
                f"{Fr5DirectDriver._cartesian_tracking_feedback(self)}"
            ) from error
        elapsed = time.monotonic() - started_at
        if self._motion_statistics_since <= 0.0:
            self._motion_statistics_since = started_at
            self._motion_statistics_packets = 0
            self._motion_statistics_nonzero_packets = 0
            self._motion_statistics_max_rpc_s = 0.0
        self._motion_statistics_packets += 1
        packet_moves = any(sanitized_desc_pos)
        if mode == 0 and self._latest_pose is not None:
            packet_moves = any(
                abs(sanitized_desc_pos[i] - self._latest_pose[i]) > 1e-9
                for i in range(3)
            )
        self._motion_statistics_nonzero_packets += int(packet_moves)
        self._motion_statistics_max_rpc_s = max(
            self._motion_statistics_max_rpc_s, elapsed
        )
        statistics_duration = time.monotonic() - self._motion_statistics_since
        if statistics_duration >= 2.0:
            self.get_logger().info(
                "Cartesian servo send rate: "
                f"{self._motion_statistics_packets / statistics_duration:.1f} Hz "
                f"(configured {self._motion_rate_hz:.1f} Hz), "
                "nonzero packets "
                f"{self._motion_statistics_nonzero_packets / statistics_duration:.1f} Hz, "
                f"maximum RPC {self._motion_statistics_max_rpc_s:.4f} s."
            )
            self._motion_statistics_since = 0.0
        if elapsed > 0.05:
            self.get_logger().warning(
                f"ServoCart mode {mode} RPC took {elapsed:.3f} s."
            )
        if elapsed > self._command_timeout:
            # Feedback can remain healthy while the command channel is
            # blocked. A successful call keeps the current task active, but
            # drops every stale velocity/target and resumes from live TCP.
            if code == 0:
                self._restart_motion_cadence_after_delay(elapsed)
            else:
                raise RuntimeError(
                    "FR5 Cartesian command timing lost with failed RPC: "
                    f"ServoCart returned {code} after {elapsed:.3f} s "
                    f"(limit {self._command_timeout:.3f} s)"
                )
        return code

    def _cartesian_tracking_feedback(self):
        state = getattr(self, "_last_realtime_state", None)
        if state is None:
            return "no FR5 state snapshot"
        actual = getattr(state, "actual_TCP_Speed", ())[:3]
        cabinet_target = getattr(state, "target_TCP_Speed", ())[:3]
        actual_speed = f"{math.hypot(*actual):.1f}" if len(actual) == 3 else "n/a"
        target_speed = f"{math.hypot(*cabinet_target):.1f}" if len(cabinet_target) == 3 else "n/a"
        return (
            f"FR5 state={getattr(state, 'robot_state', '?')} "
            f"fault={getattr(state, 'main_code', '?')}/{getattr(state, 'sub_code', '?')} "
            f"safety={getattr(state, 'safety_stop0_state', '?')}/"
            f"{getattr(state, 'safety_stop1_state', '?')} "
            f"TCP actual/target={actual_speed}/{target_speed} mm/s "
            f"joints_deg={[round(v, 2) for v in getattr(state, 'jt_cur_pos', ())]}"
        )

    def _restart_motion_cadence_after_delay(self, elapsed_s):
        """Discard delayed work while keeping the current traction task active."""
        pose = self._latest_pose
        if pose is None or len(pose) != 6 or not all(math.isfinite(v) for v in pose):
            raise RuntimeError("FR5 TCP pose unavailable after delayed Cartesian command")
        self._motion_recovery_generation += 1
        self._motion_recovery_active = True
        self._motion_recovery_velocity = [0.0, 0.0, 0.0]
        self._twist = Twist()
        self._last_command_at = 0.0
        self._cartesian_target_pose = list(pose)
        self._tracking_limit_since = None
        self._tracking_limit_anchor_pose = None
        self._velocity_epoch_ns = self.get_clock().now().nanoseconds
        recovered_at = time.monotonic()
        self._last_motion_at = recovered_at
        self._next_motion_at = recovered_at + self._motion_period_s
        self.get_logger().warning(
            f"ServoCart succeeded after {elapsed_s:.3f} s; "
            "traction remains active. Discarded delayed target lead and velocities; "
            "waiting for fresh commands to resume from live TCP at bounded acceleration."
        )

    def _limit_motion_recovery_velocity(self, linear, motion_dt):
        # Contact, command expiry and the operator's stop remain immediate.
        # Keep this guard for the rest of the servo session so dropping the
        # recovery flag cannot itself introduce a speed discontinuity.
        if not any(linear):
            self._motion_recovery_velocity = [0.0, 0.0, 0.0]
            return linear
        previous = self._motion_recovery_velocity
        delta = [linear[i] - previous[i] for i in range(3)]
        magnitude = math.sqrt(sum(value * value for value in delta))
        maximum_change = 0.08 * motion_dt
        scale = min(1.0, maximum_change / magnitude) if magnitude > 0.0 else 1.0
        result = [previous[i] + delta[i] * scale for i in range(3)]
        self._motion_recovery_velocity = result
        return result

    def _limit_direction_search(self, linear, now):
        if self._direction_search_stopped:
            return [0.0, 0.0, 0.0]
        if self._direction_search_started_at is None and not any(linear):
            return linear
        if self._latest_pose is None or len(self._latest_pose) < 3:
            raise RuntimeError("FR5 TCP feedback is unavailable during direction search")
        pose = [float(value) for value in self._latest_pose[:3]]
        if not all(math.isfinite(value) for value in pose):
            raise RuntimeError("FR5 TCP feedback is invalid during direction search")
        if self._direction_search_started_at is None:
            # Start the local guard with the first actual motion packet,
            # after controller activation has finished.
            self._direction_search_started_at = now
            self._direction_search_start_pose = pose
        elapsed = now - self._direction_search_started_at
        travel_m = math.sqrt(sum(
            ((position - start) / 1000.0) ** 2
            for position, start in zip(pose, self._direction_search_start_pose)
        ))
        if (
            elapsed >= self._direction_search_max_duration_s
            or travel_m >= self._direction_search_max_travel_m
        ):
            self._direction_search_stopped = True
            self.get_logger().warning(
                "Direction search stopped at the driver bound: "
                f"{elapsed:.3f} s, {travel_m:.4f} m; "
                "waiting for the manager to finish the search."
            )
            return [0.0, 0.0, 0.0]
        return linear

    def _send_motion(self, now, dt):
        # Assisted drag runs continuously inside the FR5 controller. Never
        # interleave host-side ServoCart packets with that controller mode.
        if self._native_drag_active:
            return
        if getattr(self, "_teach_drag_motion_blocked", False):
            return
        if not self._servo_enabled:
            return
        if self._hardware_fault_latched or self._hardware_emergency_latched:
            return
        # Advance one nominal cmdT per actual packet, without shrinking
        # increments on early timer callbacks. Preserve the scheduled phase
        # across ordinary jitter, and discard missed slots after a stall.
        # The small tolerance avoids halving the send rate at 9.999 ms while
        # the fixed deadline prevents that allowance accumulating extra moves.
        next_motion_at = self._next_motion_at
        early_tolerance = min(0.001, self._motion_period_s * 0.1)
        if now + early_tolerance < next_motion_at:
            return
        # A late packet must not be followed by the next scheduled packet
        # only 1 ms later. Bound the physical send interval as well as the
        # long-term phase; ordinary 9.999 ms timer jitter remains admissible.
        if (
            self._last_motion_at > 0.0
            and now - self._last_motion_at < self._motion_period_s - early_tolerance
        ):
            return
        if next_motion_at <= 0.0 or now - next_motion_at >= self._motion_period_s:
            self._next_motion_at = now + self._motion_period_s
        else:
            self._next_motion_at = next_motion_at + self._motion_period_s
        self._last_motion_at = now
        motion_dt = self._motion_period_s

        if self._auto_tension_active:
            displacement = [
                self._latest_pose[i] - self._auto_tension_start_pose[i]
                for i in range(3)
            ]
            travel_mm = math.sqrt(
                sum(
                    (self._latest_pose[i] - self._auto_tension_start_pose[i]) ** 2
                    for i in range(3)
                )
            )
            force_change = [
                self._latest_wrench[i] - self._auto_tension_baseline[i]
                for i in range(3)
            ]
            if travel_mm > 0.5:
                travel_direction = [value / travel_mm for value in displacement]
                force_increase = sum(
                    force_change[i] * travel_direction[i] for i in range(3)
                )
            else:
                force_increase = 0.0
            if force_increase >= 10.0:
                self._end_servo("auto-tension force limit")
                self._servo_enabled = False
                self._auto_tension_active = False
                self.get_logger().warning(
                    "Auto tension stopped at the 10 N diagnostic limit."
                )
                return
            if force_increase >= 1.5:
                if self._auto_tension_since is None:
                    self._auto_tension_since = now
                elif now - self._auto_tension_since >= 0.2:
                    self._end_servo("auto-tension completion")
                    self._servo_enabled = False
                    self._auto_tension_active = False
                    self.get_logger().info(
                        f"{self._auto_tension_label} tension found at "
                        f"+{force_increase:.2f} N after {travel_mm:.2f} mm."
                    )
                    return
            else:
                self._auto_tension_since = None
            if travel_mm >= self._tension_search_max_mm:
                self._end_servo("auto-tension travel limit")
                self._servo_enabled = False
                self._auto_tension_active = False
                self.get_logger().warning(
                    f"{self._auto_tension_label} tension search reached "
                    f"{self._tension_search_max_mm:.0f} mm without stable tension."
                )
                return
            increment = [value * motion_dt / 0.01 for value in self._auto_tension_increment]
            code = self._servo_cart(self._auto_tension_mode, increment)
            if code != 0:
                raise RuntimeError(
                    f"ServoCart {self._auto_tension_label} tension search failed: {code}"
                )
            return
        if self._return_active:
            elapsed_s = min(self._return_duration_s, now - self._return_started_at)
            phase = min(1.0, max(0.0, elapsed_s / self._return_duration_s))
            alpha = 10.0 * phase**3 - 15.0 * phase**4 + 6.0 * phase**5
            target = [
                start + alpha * (target - start)
                for start, target in zip(self._return_start_pose, self._return_target_pose)
            ]
            code = self._servo_cart(0, target)
            if alpha >= 1.0:
                self._end_servo("position return completion")
                self._servo_enabled = False
                self._return_active = False
                self._return_target_pose = None
            if code != 0:
                raise RuntimeError(f"ServoCart return-zero failed: {code}")
            return

        hold = getattr(self, "_hold_to_move", False)
        frame = self._hold_feedback(now) if hold else None
        if hold and frame is None:
            self._stop_hold_on_invalid_feedback()
            return
        command_fresh = now - self._last_command_at <= self._command_timeout
        linear = [self._twist.linear.x, self._twist.linear.y, self._twist.linear.z]
        magnitude = math.sqrt(sum(value * value for value in linear))
        speed_limit = (
            self._direction_search_max_speed
            if self._traction_mode == TractionCommand.DIRECTION_SEARCH
            else self._max_speed
        )
        if not command_fresh or self._traction_mode == TractionCommand.DISABLED:
            linear = [0.0, 0.0, 0.0]
        elif magnitude > speed_limit and magnitude > 0.0:
            linear = [value * speed_limit / magnitude for value in linear]
        if self._traction_mode == TractionCommand.DIRECTION_SEARCH:
            linear = self._limit_direction_search(linear, now)
        if getattr(self, "_motion_recovery_active", False):
            linear = self._limit_motion_recovery_velocity(linear, motion_dt)
        if hold and (
            not self._hold_intent_live(now)
            or self._traction_mode not in _HOLD_MOTION_MODES
            or (self._traction_mode == TractionCommand.DIRECTION_SEARCH
                and self._hold_intent_direction != 1)
        ):
            linear = [0.0, 0.0, 0.0]
        if self._traction_mode == TractionCommand.DRAG:
            # Retained private host drag uses tool-frame increments. Native
            # EndForceDragControl never reaches this branch.
            increment = [value * motion_dt * 1000.0 for value in linear]
            code = self._servo_cart(2, increment + [0.0, 0.0, 0.0])
        else:
            # Use an explicit trajectory rather than relying on the
            # controller's incremental tracking behavior. Keep a base pose so
            # every accepted packet advances it by exactly v*cmdT. Bound
            # following error instead of accumulating a catch-up move.
            pose = list(frame[1]) if hold else self._latest_pose
            if pose is None or len(pose) != 6 or not all(math.isfinite(v) for v in pose):
                raise RuntimeError("FR5 TCP pose unavailable for Cartesian trajectory")
            if self._cartesian_target_pose is None or not any(linear):
                # A stop cancels the outstanding lead; never keep driving
                # toward an old target after contact or command expiry.
                self._cartesian_target_pose = list(pose)
                self._tracking_limit_since = None
                self._tracking_limit_anchor_pose = None
            target = list(self._cartesian_target_pose)
            existing_error_mm = math.sqrt(sum((target[i] - pose[i]) ** 2 for i in range(3)))
            if existing_error_mm > 2.0 * self._max_servo_tracking_error_mm:
                raise RuntimeError(
                    f"FR5 Cartesian trajectory not following: {existing_error_mm:.3f} mm "
                    "unexpected deviation from the bounded target"
                )
            for i in range(3):
                target[i] += self._base_servo_sign * linear[i] * motion_dt * 1000.0
            tracking_error_mm = math.sqrt(sum((target[i] - pose[i]) ** 2 for i in range(3)))
            if tracking_error_mm > self._max_servo_tracking_error_mm:
                # The high-speed search can briefly lead the live TCP by
                # more than one low-speed target step. Limit the lead itself
                # instead of turning one such sample into a hardware fault.
                scale = self._max_servo_tracking_error_mm / tracking_error_mm
                for i in range(3):
                    target[i] = pose[i] + (target[i] - pose[i]) * scale
                if self._tracking_limit_since is None:
                    self._tracking_limit_since = now
                    self._tracking_limit_anchor_pose = list(pose[:3])
                    self._tracking_limit_report_at = now
                    self.get_logger().warning(
                        "Cartesian target lead limited to "
                        f"{self._max_servo_tracking_error_mm:.1f} mm; dropping excess advance"
                    )
                displacement = [pose[i] - self._tracking_limit_anchor_pose[i] for i in range(3)]
                commanded_speed = math.hypot(*linear)
                if hold and self._traction_mode == _HOLD_JOG and commanded_speed > 0.0:
                    # Motion sideways or against the held direction does not
                    # count as progress toward the requested displacement.
                    progress_mm = self._base_servo_sign * sum(
                        offset * velocity for offset, velocity in zip(displacement, linear)
                    ) / commanded_speed
                    if now - getattr(self, "_tracking_limit_report_at", now) >= 2.0:
                        self._tracking_limit_report_at = now
                        self.get_logger().warning(
                            f"Cartesian lead remains bounded at {self._max_servo_tracking_error_mm:.1f} mm; "
                            f"host request={commanded_speed * 1000:.1f} mm/s; "
                            f"{Fr5DirectDriver._cartesian_tracking_feedback(self)}"
                        )
                else:
                    progress_mm = math.hypot(*displacement)
                if progress_mm >= 0.5:
                    self._tracking_limit_since = now
                    self._tracking_limit_anchor_pose = list(pose[:3])
                elif now - self._tracking_limit_since >= 1.0:
                    raise RuntimeError(
                        "FR5 Cartesian trajectory not following: target lead bounded but "
                        "TCP made less than 0.5 mm progress in 1 s"
                    )
            else:
                self._tracking_limit_since = None
                self._tracking_limit_anchor_pose = None
            if hold and (
                self._hardware_fault_latched or self._hardware_emergency_latched
                or not self._servo_enabled or self._teach_drag_motion_blocked
            ):
                return
            recovery_generation = getattr(self, "_motion_recovery_generation", 0)
            code = self._servo_cart(0, target)
            # A successful delayed RPC may have reanchored to current TCP;
            # never overwrite that recovery with the pre-delay target.
            if code == 0 and recovery_generation == getattr(
                self, "_motion_recovery_generation", 0
            ):
                self._cartesian_target_pose = target
        if code != 0:
            raise RuntimeError(f"ServoCart traction failed: {code}")

    def _feedback_loop(self):
        """Publish feedback independently of potentially slow motion RPCs."""
        period = 1.0 / self._rate_hz
        feedback_fault_reported = False
        while not self._feedback_stop_event.is_set():
            now = time.monotonic()
            try:
                state_snapshot = self._read_realtime_state(now)
                if state_snapshot is not None:
                    joints, pose, speeds, wrench, tcp_speed = state_snapshot
                    state = self._last_realtime_state
                    if not Fr5DirectDriver._recovery_protection_clear(state):
                        self._recovery_blocked_at = now
                    self._recovery_frame = (now, state)
                    self._latest_joints, self._latest_pose = list(joints), list(pose)
                    self._latest_joint_speeds = list(speeds)
                    self._latest_wrench = list(wrench)
                    if getattr(self, "_hold_to_move", False):
                        self._hold_joint_frame = (now, tuple(pose), tuple(joints), tuple(speeds))
                    self._publish_feedback(
                        self.get_clock().now().to_msg(), joints, speeds, wrench, pose, tcp_speed
                    )
                    self._publish_health(not self._hardware_fault_latched)
                    if self._hold_to_move:
                        self._publish_hold_feedback(now)
                    feedback_fault_reported = False
                # No new packet means no new health confirmation. The manager
                # will use the last real feedback timestamp for stale detection.
            except Exception as error:  # noqa: BLE001  # Hardware faults must latch health loss.
                if not isinstance(error, _RealtimeStateStale):
                    self._recovery_blocked_at = now
                self._hardware_fault_latched = True
                self._publish_health(False)
                if not feedback_fault_reported:
                    self.get_logger().error(str(error))
                    self._feedback_fault_stop_requested.set()
                    feedback_fault_reported = True
            self._feedback_stop_event.wait(period)

    def _stop_on_driver_fault(self, context):
        self._hardware_fault_latched = True
        self._twist = Twist()
        self._last_command_at = 0.0
        self._publish_health(False)
        if self._stop_native_drag_best_effort(context) != 0:
            self._disable_after_failed_native_stop(context)
        servo_stopped = False
        if self._servo_enabled:
            servo_stopped = self._end_servo(context) == 0
            if not servo_stopped:
                self._disable_after_failed_servo_stop(context)
        self._servo_enabled = False
        if servo_stopped and getattr(self, "_hold_to_move", False):
            self._fault_manual_handoff_pending = True
        self._return_active = False
        self._return_target_pose = None
        self._auto_tension_active = False

    def _tick(self):
        """Run motion commands without holding up the feedback publisher."""
        feedback_stop_request = getattr(self, "_feedback_fault_stop_requested", None)
        if feedback_stop_request is not None and feedback_stop_request.is_set():
            feedback_stop_request.clear()
            # All command-channel RPCs use the ROS executor. The feedback
            # thread cannot send a stop through an in-flight ServoCart proxy.
            Fr5DirectDriver._stop_on_driver_fault(self, "feedback fault")
            return
        if getattr(self, "_fault_manual_handoff_pending", False):
            self._fault_manual_handoff_pending = False
            restored = self._restore_manual_after_hold_stop(allow_latched_fault=True)
            if restored is True:
                Fr5DirectDriver._confirm_command_handoff(self)
                Fr5DirectDriver._report_manual_handoff(self, 2)
            elif restored is False:
                if not self._hardware_emergency_latched:
                    Fr5DirectDriver._schedule_manual_retry(self)
        now = time.monotonic()
        manual_retry_at = getattr(self, "_manual_retry_at", None)
        if manual_retry_at is not None and now >= manual_retry_at:
            Fr5DirectDriver._retry_manual_handoff(self, now)
            now = time.monotonic()
        Fr5DirectDriver._try_command_link_recovery(self)
        dt = now - self._last_tick
        self._last_tick = now
        try:
            # Only ambiguous manual/state-4 frames use the bounded read RPC.
            Fr5DirectDriver._poll_ambiguous_physical_teach(self, now)
            self._send_motion(now, dt)
        except Exception as error:  # noqa: BLE001  # Hardware faults must latch health loss.
            self.get_logger().error(str(error))
            frame = getattr(self, "_recovery_frame", None)
            now = time.monotonic()
            self._command_fault_at = now if (
                isinstance(error, _ServoConnectTimeout) and self._hold_to_move and self._servo_enabled
                and not self._hardware_fault_latched and not self._hardware_emergency_latched
                and frame is not None and 0.0 <= now - frame[0] <= self._command_timeout
                and Fr5DirectDriver._recovery_protection_clear(frame[1])
            ) else None
            self._command_handoff_at = None
            Fr5DirectDriver._stop_on_driver_fault(self, "motion fault")

    def destroy_node(self):
        self._feedback_stop_event.set()
        if self._feedback_thread.is_alive():
            self._feedback_thread.join(timeout=1.0)
        if self._servo_enabled:
            self._end_servo("driver shutdown")
        if self._stop_native_drag_best_effort("driver shutdown") != 0:
            self._disable_after_failed_native_stop("driver shutdown")
        try:
            self._robot.CloseRPC()
        finally:
            self._command_transport.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = Fr5DirectDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
