"""Single-owner ROS2 bridge for the FR5 traction workstation.

The web process never connects to the Fairino SDK.  It only subscribes to
ROS2 feedback and calls the traction manager services.
"""

from __future__ import annotations

import copy
import math
import threading
import time
from typing import Any

from .hold_input import HoldFeedback


class RosBridgeError(RuntimeError):
    """Raised when ROS2 is unavailable or rejects a request."""


STATE_NAMES = {
    0: "INITIALIZING",
    1: "READY",
    2: "MANUAL_SETUP",
    3: "PRETENSION",
    4: "CALIBRATING",
    5: "DIRECTION_LOCKED",
    6: "TRACTION",
    7: "RELEASING",
    8: "COMPLETED",
    9: "FAULT",
    10: "EMERGENCY_STOP",
    11: "DRAGGING",
    12: "POSITION_HOLD",
}

# Manager services acknowledge requests immediately; hardware recovery may wait
# for cleanup, sensor activation and fresh controller feedback.
SERVICE_RESPONSE_TIMEOUT_S = {
    # Recovery can wait for ServoMoveEnd, force-sensor activation and fresh
    # controller feedback. The old 2 s default returned an HTTP failure while
    # the hardware RPC was still running (leaving the manager in ESTOP).
    "hardware_emergency_recover": 20.0,
    "hardware_emergency_stop": 8.0,
    "workstation_power_on": 12.0,
    "workstation_power_off": 12.0,
}


class RosBridge:
    """Thread-safe snapshots and service calls backed by one rclpy node."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._mode_transition_lock = threading.Lock()
        self._context: Any = None
        self._node: Any = None
        self._executor: Any = None
        self._thread: threading.Thread | None = None
        self._clients: dict[str, Any] = {}
        self._parameter_clients: dict[str, Any] = {}
        self._heartbeat_publisher: Any = None
        self._hold_publisher: Any = None
        self._timed_hold_publisher: Any = None
        self._hold_message: Any = None
        self._timed_hold = False
        self._started = False
        self._last_joint_at = 0.0
        self._last_traction_at = 0.0
        self._sequence = 0
        self._hold_stop_sequence = 0
        self._expected_hold_parameters: dict[str, float] = {}
        self._fr5: dict[str, Any] = {
            "valid": False,
            "frame_id": "base_link",
            "joint_names": [],
            "joint_position_rad": [],
            "joint_position_deg": [],
            "joint_velocity_rad_s": [],
            "joint_velocity_deg_s": [],
        }
        self._traction: dict[str, Any] = {
            "valid": False,
            "state": 0,
            "state_name": "INITIALIZING",
            "ready": False,
            "operation_mode": 2,
            "calibrated": False,
            "target_force_max_n": None,
            "direction_available": False,
            "direction_locked": False,
            "message": "等待 ROS2 牵引管理器状态",
        }
        self._history: dict[str, Any] = {"valid": False, "summaries": []}
        self._manual_handoff_status = 0
        self._robot_mode: int | None = None
        self._robot_mode_at = 0.0

    def start(self) -> None:
        try:
            import rclpy
            from fr_traction.msg import TractionHistory, TractionStatus
            from fr_traction.srv import SetTargetForce
            from rcl_interfaces.srv import SetParametersAtomically
            from rclpy.context import Context
            from rclpy.signals import SignalHandlerOptions
            from sensor_msgs.msg import JointState
            from std_msgs.msg import Empty, Int8
            from std_srvs.srv import Trigger
        except ImportError:
            return

        try:
            from fr_traction.srv import SetOperationMode
        except ImportError:
            # The archived first-version runtime predates the mode service.
            # It can still run its original constant-force workflow.
            SetOperationMode = None

        try:
            from fr_traction.srv import WorkstationPowerOff
        except ImportError:
            # Old installed interfaces cannot send the new bounded request.
            WorkstationPowerOff = None

        # Uvicorn owns SIGINT/SIGTERM and shuts this context down through
        # the ASGI lifespan, after the pedal task publishes its final stop.
        self._context = Context()
        rclpy.init(args=None, context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        self._node = rclpy.create_node("fr5_traction_workstation_bridge", context=self._context)
        qos = 10
        history_qos = rclpy.qos.QoSProfile(
            depth=1,
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._node.create_subscription(
            JointState, "/joint_states", self._on_joint_state, qos
        )
        self._node.create_subscription(
            TractionStatus, "/traction/status", self._on_traction, qos
        )
        self._node.create_subscription(
            TractionHistory, "/traction/history", self._on_history, history_qos
        )
        self._node.create_subscription(
            Int8, "/controller_manager/manual_handoff_status", self._on_manual_handoff_status, history_qos
        )
        self._node.create_subscription(Int8, "/controller_manager/robot_mode", self._on_robot_mode, 1)
        self._heartbeat_publisher = self._node.create_publisher(
            Empty, "/traction/ui_heartbeat", qos
        )
        from rclpy.duration import Duration

        self._hold_message = Int8
        self._hold_publisher = self._node.create_publisher(
            Int8, "/traction/hold_intent",
            rclpy.qos.QoSProfile(depth=1, lifespan=Duration(seconds=0.2)),
        )
        self._timed_hold_publisher = None
        try:
            from fr_traction.msg import TimedHoldIntent
        except ImportError:
            pass
        else:
            self._timed_hold = TimedHoldIntent
            self._timed_hold_publisher = self._node.create_publisher(
                TimedHoldIntent, "/traction/local_hold_intent", rclpy.qos.QoSProfile(depth=1),
            )
        self._clients = {
            "prepare": self._node.create_client(Trigger, "/traction/prepare"),
            "start": self._node.create_client(Trigger, "/traction/start"),
            "stop": self._node.create_client(Trigger, "/traction/stop"),
            "workstation_power_on": self._node.create_client(Trigger, "/traction/workstation_power_on"),
            "unload": self._node.create_client(Trigger, "/traction/unload"),
            "set_target_force_limit": self._node.create_client(
                SetParametersAtomically, "/traction_manager/set_parameters_atomically"
            ),
            "emergency_stop": self._node.create_client(
                Trigger, "/traction/emergency_stop"
            ),
            "hardware_emergency_stop": self._node.create_client(
                Trigger, "/traction/hardware_emergency_stop"
            ),
            "hardware_emergency_recover": self._node.create_client(
                Trigger, "/traction/hardware_emergency_recover"
            ),
            "reset_fault": self._node.create_client(Trigger, "/traction/reset_fault"),
            "reset_transient_fault": self._node.create_client(Trigger, "/traction/reset_transient_fault"),
            "auto_recovery_check": self._node.create_client(Trigger, "/traction/auto_recovery_check"),
            "set_target_force": self._node.create_client(
                SetTargetForce, "/traction/set_target_force"
            ),
        }
        if WorkstationPowerOff is not None:
            self._clients["workstation_power_off"] = self._node.create_client(
                WorkstationPowerOff, "/traction/workstation_power_off"
            )
        if SetOperationMode is not None:
            self._clients["set_operation_mode"] = self._node.create_client(
                SetOperationMode, "/traction/set_operation_mode"
            )
        from rclpy.executors import MultiThreadedExecutor

        self._executor = MultiThreadedExecutor(num_threads=2, context=self._context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()
        self._started = True

    def stop(self) -> None:
        self._started = False
        self._hold_publisher = None
        self._timed_hold_publisher = None
        self._heartbeat_publisher = None
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=1.0)
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._node is not None:
            self._node.destroy_node()
        if self._context is not None:
            self._context.try_shutdown()
        self._thread = None
        self._executor = None
        self._node = None
        self._context = None
        self._clients = {}
        self._parameter_clients = {}

    @staticmethod
    def _stamp_seconds(message: Any) -> float:
        stamp = getattr(getattr(message, "header", None), "stamp", None)
        if stamp is None:
            return 0.0
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _on_joint_state(self, message: Any) -> None:
        positions_by_name = {
            _joint_index(name): float(value)
            for name, value in zip(message.name, message.position)
            if _joint_index(name) is not None
        }
        velocities_by_name = {
            _joint_index(name): float(value)
            for name, value in zip(message.name, message.velocity)
            if _joint_index(name) is not None
        }
        if set(positions_by_name) != set(range(6)) or any(
            not _finite(positions_by_name[index]) for index in range(6)
        ):
            return
        if set(velocities_by_name) != set(range(6)) or any(
            not _finite(velocities_by_name[index]) for index in range(6)
        ):
            return
        positions = [positions_by_name[index] for index in range(6)]
        velocities = [velocities_by_name[index] for index in range(6)]
        import math

        with self._lock:
            self._fr5 = {
                "valid": True,
                "frame_id": "base_link",
                "joint_names": [f"j{index + 1}" for index in range(6)],
                "joint_position_rad": positions,
                "joint_position_deg": [math.degrees(value) for value in positions],
                "joint_velocity_rad_s": velocities,
                "joint_velocity_deg_s": [math.degrees(value) for value in velocities],
            }
            self._last_joint_at = time.monotonic()
            self._sequence += 1

    def _on_traction(self, message: Any) -> None:
        reported_target_limit = getattr(message, "target_force_max_n", None)
        direction = message.locked_direction_base
        ee = message.ee_position_base
        force_vector = [float(message.fx), float(message.fy), float(message.fz)]
        reported_force_direction = getattr(message, "measured_force_direction_base", None)
        force_direction = (
            [
                float(reported_force_direction.x),
                float(reported_force_direction.y),
                float(reported_force_direction.z),
            ]
            if bool(getattr(message, "force_direction_valid", False))
            and reported_force_direction is not None
            else _normalized(force_vector, minimum_norm=1.0)
        )
        locked_direction = [float(direction.x), float(direction.y), float(direction.z)]
        recorded = getattr(message, "hold_recorded_direction_base", None)
        recorded_axis = (float(recorded.x), float(recorded.y), float(recorded.z)) if recorded is not None else None
        if recorded_axis and (not all(map(math.isfinite, recorded_axis)) or _vector_norm(recorded_axis) < 0.9):
            recorded_axis = None
        reported_increase_direction = getattr(message, "increase_direction_base", None)
        increase_direction = locked_direction if _vector_norm(locked_direction) >= 0.9 else None
        if reported_increase_direction is not None:
            candidate = [
                float(reported_increase_direction.x),
                float(reported_increase_direction.y),
                float(reported_increase_direction.z),
            ]
            if _vector_norm(candidate) >= 0.9:
                increase_direction = candidate
        if increase_direction is None and force_direction:
            increase_direction = force_direction
        reported_decrease_direction = getattr(message, "decrease_direction_base", None)
        decrease_direction = None
        if reported_decrease_direction is not None:
            decrease_direction = _normalized([
                float(reported_decrease_direction.x),
                float(reported_decrease_direction.y),
                float(reported_decrease_direction.z),
            ], minimum_norm=0.9)
        reported_lateral_velocity = getattr(message, "lateral_correction_velocity_base", None)
        lateral_velocity = (
            [
                float(reported_lateral_velocity.x),
                float(reported_lateral_velocity.y),
                float(reported_lateral_velocity.z),
            ]
            if reported_lateral_velocity is not None
            else [0.0, 0.0, 0.0]
        )
        with self._lock:
            hold_direction = int(getattr(message, "hold_direction", 0))
            completion = getattr(message, "hold_completion_count", None)
            if hold_direction == 0 and (
                self._traction.get("hold_direction", 0) != 0
                or completion != self._traction.get("hold_completion_count")
            ):
                self._hold_stop_sequence += 1
            self._traction = {
                "valid": True,
                "state": int(message.state),
                "state_name": STATE_NAMES.get(int(message.state), "UNKNOWN"),
                "operation_mode": int(getattr(message, "operation_mode", 2)),
                "calibrated": bool(getattr(message, "calibrated", False)),
                "direction_available": bool(getattr(message, "direction_available", False)),
                "direction_locked": bool(getattr(message, "direction_locked", False)),
                "hold_to_move": bool(getattr(message, "hold_to_move", False)),
                "hold_direction": hold_direction,
                "hold_completion_count": completion,
                "hold_speed_mm_s": getattr(message, "hold_speed_mm_s", None),
                "hold_slack_force_n": getattr(message, "hold_slack_force_n", None),
                "hold_direction_lock_force_n": getattr(message, "hold_direction_lock_force_n", None),
                "hold_rope_slack": getattr(message, "hold_rope_slack", None),
                "pose_compensation_enabled": bool(getattr(message, "pose_compensation_enabled", False)),
                "pose_compensation_supported": bool(getattr(message, "pose_compensation_supported", False)),
                "hold_reverse_available": bool(getattr(message, "hold_reverse_available", False)),
                "hold_recorded_direction_base": recorded_axis,
                "hold_boundary_blocked": bool(getattr(message, "hold_boundary_blocked", False)),
                "hold_boundary_direction": int(getattr(message, "hold_boundary_direction", 0)),
                "position_reached": bool(getattr(message, "position_reached", False)),
                "ready": bool(message.ready),
                "target_force_n": float(message.target_force_n),
                "target_force_max_n": (
                    float(reported_target_limit) if reported_target_limit is not None else None
                ),
                "actual_force_n": float(message.actual_force_n),
                "lateral_force_n": float(message.lateral_force_n),
                "force_vector_n": force_vector,
                "force_direction_base": force_direction,
                "increase_direction_base": increase_direction,
                "decrease_direction_base": decrease_direction,
                "locked_direction_base": locked_direction,
                "ee_position_base_m": [float(ee.x), float(ee.y), float(ee.z)],
                "axis_displacement_m": float(message.axis_displacement_m),
                "velocity_cmd_mps": float(message.velocity_cmd_mps),
                "direction_track_state": int(getattr(message, "direction_track_state", 4)),
                "direction_correction_active": bool(
                    getattr(message, "direction_correction_active", False)
                ),
                "direction_error_rad": float(getattr(message, "direction_error_rad", 0.0)),
                "direction_fast_slow_error_rad": float(
                    getattr(message, "direction_fast_slow_error_rad", 0.0)
                ),
                "direction_entry_threshold_rad": float(
                    getattr(message, "direction_entry_threshold_rad", 0.0)
                ),
                "direction_correction_velocity_mps": float(
                    getattr(message, "direction_correction_velocity_mps", 0.0)
                ),
                "direction_correction_displacement_m": float(
                    getattr(message, "direction_correction_displacement_m", 0.0)
                ),
                "lateral_correction_velocity_base": lateral_velocity,
                "fault_code": str(message.fault_code),
                "stop_reason": str(message.stop_reason),
                "message": str(getattr(message, "message", "")),
            }
            self._last_traction_at = time.monotonic()
            self._sequence += 1

    @staticmethod
    def _summary_to_dict(summary: Any) -> dict[str, Any]:
        return {
            "session_id": summary.session_id,
            "operation_mode": int(getattr(summary, "operation_mode", 0)),
            "start_time": {
                "sec": summary.start_time.sec,
                "nanosec": summary.start_time.nanosec,
            },
            "end_time": {
                "sec": summary.end_time.sec,
                "nanosec": summary.end_time.nanosec,
            },
            "target_force_n": float(summary.target_force_n),
            "average_force_n": float(summary.average_force_n),
            "max_force_n": float(summary.max_force_n),
            "final_state": int(summary.final_state),
            "stop_reason": summary.stop_reason,
            "record_path": summary.record_path,
        }

    def _on_history(self, message: Any) -> None:
        with self._lock:
            self._history = {
                "valid": True,
                "summaries": [self._summary_to_dict(item) for item in message.summaries],
            }

    def _on_manual_handoff_status(self, message: Any) -> None:
        with self._lock:
            self._manual_handoff_status = int(message.data)

    def _on_robot_mode(self, message: Any) -> None:
        with self._lock:
            self._robot_mode = int(message.data)
            self._robot_mode_at = time.monotonic()

    def snapshot(self, *, include_history: bool = True) -> dict[str, Any]:
        with self._lock:
            now = time.monotonic()
            fr5 = copy.deepcopy(self._fr5)
            fr5["robot_mode"] = self._robot_mode if now - self._robot_mode_at <= 0.5 else None
            traction = copy.deepcopy(self._traction)
            traction["manual_handoff_status"] = self._manual_handoff_status
            history = copy.deepcopy(self._history) if include_history else None
            joint_age_ms = (
                None if self._last_joint_at == 0 else int((now - self._last_joint_at) * 1000)
            )
            traction_age_ms = (
                None
                if self._last_traction_at == 0
                else int((now - self._last_traction_at) * 1000)
            )
            sequence = self._sequence
            hold_parameters_synced = self._hold_parameters_synced(traction)
            hold_input_healthy = self._hold_input_healthy(now)
        if traction.get("hold_to_move") and traction.get("ready"):
            if not hold_input_healthy:
                traction["ready"] = False
                traction["message"] = "等待新鲜机械臂反馈"
            elif not hold_parameters_synced:
                traction["ready"] = False
                traction["message"] = "正在同步加减力参数"
        traction["hold_input_feedback_healthy"] = hold_input_healthy
        fr5["data_age_ms"] = joint_age_ms
        traction["data_age_ms"] = traction_age_ms
        fr5["connected"] = bool(fr5.get("valid") and joint_age_ms is not None and joint_age_ms <= 500)
        traction["connected"] = bool(
            traction.get("valid") and traction_age_ms is not None and traction_age_ms <= 500
        )
        result = {
            "schema_version": "2.0",
            "timestamp_wall": time.time(),
            "sequence": sequence,
            "connected": bool(fr5["connected"] and traction["connected"]),
            "frame_id": "base_link",
            "fr5": fr5,
            "traction": traction,
        }
        if include_history:
            result["history"] = history
        return result

    def _hold_input_healthy(self, now: float) -> bool:
        return not self._hold_input_health_problem(now)

    def _hold_input_health_problem(self, now: float) -> str:
        traction = self._traction
        if not self._started or not traction.get("hold_to_move") or not traction.get("calibrated"):
            return "bridge or hold-mode calibration not ready"
        joint_age = now - self._last_joint_at
        traction_age = now - self._last_traction_at
        if (not self._fr5.get("valid") or not 0 <= joint_age <= 0.25
                or not 0 <= traction_age <= 0.25):
            return f"joint_valid={self._fr5.get('valid')} joint_age={joint_age:.3f}s traction_age={traction_age:.3f}s"
        if traction.get("state") in (0, 9, 10, 11) or "示教" in str(traction.get("message", "")):
            return f"traction_state={traction.get('state')} message={traction.get('message')}"
        return ""

    def _hold_parameters_synced(self, traction: dict) -> bool:
        return all(traction.get(name) in (None, value)
                   for name, value in self._expected_hold_parameters.items())

    def hold_feedback(self) -> HoldFeedback:
        with self._lock:
            now = time.monotonic()
            traction = self._traction
            parameters_synced = self._hold_parameters_synced(traction)
            unhealthy_reason = self._hold_input_health_problem(now)
            healthy = not unhealthy_reason
            return HoldFeedback(
                healthy=healthy,
                ready=(healthy and parameters_synced and bool(traction.get("ready"))
                       and traction.get("hold_direction") == 0),
                reverse_available=bool(traction.get("hold_reverse_available")),
                stop_sequence=self._hold_stop_sequence,
                normal_handoff=(healthy and parameters_synced and not traction.get("ready")
                                and traction.get("stop_reason") == "HOLD_RELEASED"
                                and traction.get("message") in ("正在确认伺服停止", "等待机械臂停稳")),
                motion_active=healthy and bool(traction.get("hold_direction")),
                stop_reason=str(traction.get("stop_reason", "")),
                unhealthy_reason=unhealthy_reason,
                recovery_axis=traction.get("hold_recorded_direction_base"),
                recovery_motion_locked=(
                    traction.get("state") in (6, 7) and bool(traction.get("hold_direction"))
                    and bool(traction.get("direction_locked"))
                ),
                recovery_state_allowed=(
                    self._started and bool(self._fr5.get("valid")) and bool(traction.get("hold_to_move"))
                    and bool(traction.get("calibrated")) and traction.get("state") in (1, 6, 7, 8)
                    and not traction.get("fault_code") and "示教" not in str(traction.get("message", ""))
                ),
                recovery_forward_available=bool(traction.get("direction_locked")),
                recovery_status_at=self._last_traction_at,
            )

    def publish_hold(self, direction: int, reason: str = "HOLD_RELEASED",
                     *, resume_direction: tuple[float, float, float] | None = None) -> None:
        if self._started and self._hold_publisher is not None:
            # The legacy Int8 path has no same-axis validation for a retry.
            self._hold_publisher.publish(self._hold_message(data=direction if resume_direction is None else 0))
            if self._timed_hold_publisher is not None:
                message = self._timed_hold(
                    data=direction, monotonic_ns=time.monotonic_ns(), stop_reason=reason if not direction else "",
                )
                if resume_direction is not None:
                    message.resume_direction_base.x, message.resume_direction_base.y, message.resume_direction_base.z = (
                        resume_direction
                    )
                self._timed_hold_publisher.publish(message)

    def heartbeat(self) -> None:
        if self._heartbeat_publisher is not None:
            from std_msgs.msg import Empty

            self._heartbeat_publisher.publish(Empty())

    def call(self, name: str, target_force_n: float | None = None,
             *, confirmed_at_ns: int | None = None,
             require_already_disabled: bool = False) -> dict[str, Any]:
        if not self._started or self._node is None:
            raise RosBridgeError("ROS2牵引系统不可用，请先启动FR5牵引系统")
        client = self._clients.get(name)
        if client is None:
            raise RosBridgeError(f"未知牵引操作：{name}")
        if not client.wait_for_service(timeout_sec=0.8):
            raise RosBridgeError(f"牵引服务不可用：/traction/{name}")
        request = client.srv_type.Request()
        if name == "workstation_power_off":
            if type(confirmed_at_ns) is not int or not 0 <= time.monotonic_ns() - confirmed_at_ns <= 12_000_000_000:
                raise RosBridgeError("POWER_NOT_SAFE: 本次无载确认已超时，未发送下使能请求")
            request.confirmed_at_monotonic_ns = confirmed_at_ns
            request.operator_confirmed_unloaded = True
            request.require_already_disabled = bool(require_already_disabled)
        if target_force_n is not None:
            request.target_force_n = float(target_force_n)
        future = client.call_async(request)
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        response_timeout_s = SERVICE_RESPONSE_TIMEOUT_S.get(name, 2.0)
        if not event.wait(timeout=response_timeout_s):
            raise RosBridgeError(f"牵引服务超时：/traction/{name}")
        try:
            response = future.result()
        except Exception as error:
            raise RosBridgeError(f"牵引服务调用失败：{error}") from error
        if not response.success:
            raise RosBridgeError(response.message)
        return {"success": True, "message": response.message, "snapshot": self.snapshot()}

    def set_target_force_limit(self, limit_n: float) -> None:
        """Keep the manager's accepted targets aligned with the persisted UI range."""
        self._set_manager_double("target_force_max_n", limit_n, "目标力上限")

    def set_hold_speed(self, speed_mm_s: float) -> None:
        self._set_manager_double("hold_speed_mm_s", speed_mm_s, "加减力速度")

    def expect_hold_speed(self, speed_mm_s: float) -> None:
        with self._lock:
            self._expected_hold_parameters["hold_speed_mm_s"] = speed_mm_s

    def expect_hold_thresholds(self, thresholds: dict[str, float]) -> None:
        with self._lock:
            self._expected_hold_parameters.update(thresholds)

    def _set_manager_double(self, name: str, value: float, label: str) -> None:
        self.set_hold_parameters({name: value}, label)

    def set_hold_parameters(self, parameters: dict[str, float], label: str = "加减力参数") -> None:
        if not self._started or self._node is None:
            raise RosBridgeError(f"ROS2牵引系统不可用，{label}未保存")
        client = self._clients.get("set_target_force_limit")
        if client is None or not client.wait_for_service(timeout_sec=0.8):
            raise RosBridgeError(f"{label}参数服务不可用，设置未保存")
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue

        request = client.srv_type.Request()
        request.parameters = [Parameter(
            name=name,
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)),
        ) for name, value in parameters.items()]
        response = self._wait_for_future(client.call_async(request), 2.0, f"设置{label}")
        if not response.result.successful:
            raise RosBridgeError(response.result.reason or f"控制器拒绝{label}，设置未保存")

    def set_operation_mode(self, mode: int) -> dict[str, Any]:
        if not self._started or self._node is None:
            raise RosBridgeError("ROS2牵引系统不可用，请先启动FR5牵引系统")
        client = self._clients.get("set_operation_mode")
        if client is None or not client.wait_for_service(timeout_sec=0.8):
            raise RosBridgeError("工作模式服务不可用")
        request = client.srv_type.Request()
        request.mode = int(mode)
        response = self._wait_for_future(
            client.call_async(request), 2.0, "切换工作模式"
        )
        if not response.success:
            raise RosBridgeError(response.message)
        return {"success": True, "message": response.message, "snapshot": self.snapshot()}

    def enter_operation_mode(self, mode: int) -> dict[str, Any]:
        """Stop, wait for real stop acknowledgement, select; never start motion."""
        if mode not in (1, 2):
            raise RosBridgeError("只允许进入拖拽或牵引状态")
        with self._mode_transition_lock:
            snapshot = self.snapshot()
            traction = snapshot.get("traction", {})
            if not snapshot.get("connected") or traction.get("state") in (0, 4, 9, 10):
                raise RosBridgeError("设备未就绪，不能切换工作状态")
            if (traction.get("state") in (3, 6, 7, 11, 12)
                    or (traction.get("state") == 5 and traction.get("direction_locked"))):
                self.call("stop")
            deadline = time.monotonic() + 15.0
            selected = False
            while time.monotonic() < deadline:
                snapshot = self.snapshot()
                traction = snapshot.get("traction", {})
                if not snapshot.get("connected") or traction.get("state") in (9, 10):
                    raise RosBridgeError("连接中断或设备保护已触发，工作状态未继续切换")
                if selected and traction.get("operation_mode") == mode:
                    return {"success": True, "message": "工作状态已切换，请点击开始", "snapshot": snapshot}
                if traction.get("state") in (1, 2, 5, 8) and traction.get("ready"):
                    speeds = snapshot.get("fr5", {}).get("joint_velocity_rad_s", [])
                    if (not selected and len(speeds) == 6 and all(_finite(v) for v in speeds)
                            and sum(float(v) ** 2 for v in speeds) <= 0.02 ** 2):
                        self.set_operation_mode(mode)
                        selected = True
                        continue
                time.sleep(0.05)
            raise RosBridgeError("等待停止或工作状态确认超时，请检查设备；没有自动开始动作")

    @staticmethod
    def _wait_for_future(future: Any, timeout_s: float, operation: str) -> Any:
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout=timeout_s):
            raise RosBridgeError(f"{operation}超时")
        try:
            return future.result()
        except Exception as error:
            raise RosBridgeError(f"{operation}失败：{error}") from error

def _finite(value: float) -> bool:
    import math

    return math.isfinite(value)


def _vector_norm(vector: list[float]) -> float:
    return sum(value * value for value in vector) ** 0.5


def _normalized(vector: list[float], minimum_norm: float) -> list[float] | None:
    norm = _vector_norm(vector)
    if norm < minimum_norm or not _finite(norm):
        return None
    return [value / norm for value in vector]


def _joint_index(name: str) -> int | None:
    normalized = str(name).strip().lower().replace("-", "_")
    candidates = ("j1", "j2", "j3", "j4", "j5", "j6")
    if normalized in candidates:
        return candidates.index(normalized)
    if normalized.startswith("joint_") and normalized[6:].isdigit():
        index = int(normalized[6:]) - 1
        return index if 0 <= index < 6 else None
    if normalized.startswith("joint") and normalized[5:].isdigit():
        index = int(normalized[5:]) - 1
        return index if 0 <= index < 6 else None
    return None
