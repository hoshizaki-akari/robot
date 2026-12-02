import math
import unittest
from types import SimpleNamespace
from typing import ClassVar
from unittest.mock import Mock, patch

from backend.ros_bridge import (
    SERVICE_RESPONSE_TIMEOUT_S,
    STATE_NAMES,
    RosBridge,
    RosBridgeError,
)


class FakeHeader:
    class Stamp:
        sec = 1
        nanosec = 2

    stamp = Stamp()


class FakeVector:
    x = 1.0
    y = 2.0
    z = 3.0


class FakePoint(FakeVector):
    pass


class FakeTraction:
    header = FakeHeader()
    state = 6
    operation_mode = 1
    position_reached = False
    ready = True
    calibrated = True
    direction_available = True
    direction_locked = False
    target_force_n = 10.0
    target_force_max_n = 160.0
    actual_force_n = 9.5
    lateral_force_n = 0.2
    fx = 1.0
    fy = 2.0
    fz = 3.0
    locked_direction_base = FakeVector()
    ee_position_base = FakePoint()
    axis_displacement_m = 0.01
    velocity_cmd_mps = 0.001
    fault_code = ""
    stop_reason = ""


class FakeJoint:
    name: ClassVar[list[str]] = ["j3", "j1", "j6", "j2", "j5", "j4"]
    position: ClassVar[list[float]] = [0.0] * 6
    velocity: ClassVar[list[float]] = [0.1] * 6


class BridgeTest(unittest.TestCase):
    def test_hardware_recovery_waits_for_full_driver_sequence(self):
        self.assertGreaterEqual(SERVICE_RESPONSE_TIMEOUT_S["hardware_emergency_recover"], 15.0)

    def test_state_name_and_joint_conversion(self):
        bridge = RosBridge()
        bridge._on_joint_state(FakeJoint())
        bridge._on_traction(FakeTraction())
        snapshot = bridge.snapshot()
        self.assertEqual(STATE_NAMES[6], snapshot["traction"]["state_name"])
        self.assertEqual(1, snapshot["traction"]["operation_mode"])
        self.assertEqual(160.0, snapshot["traction"]["target_force_max_n"])
        self.assertTrue(snapshot["traction"]["calibrated"])
        self.assertTrue(snapshot["traction"]["direction_available"])
        self.assertFalse(snapshot["traction"]["direction_locked"])
        self.assertTrue(snapshot["fr5"]["valid"])
        self.assertAlmostEqual(math.degrees(0.1), snapshot["fr5"]["joint_velocity_deg_s"][0])
        self.assertIsNone(snapshot["traction"]["decrease_direction_base"])

    def test_startup_reverse_is_available_without_recorded_traction_axis(self):
        bridge = RosBridge()
        message = FakeTraction()
        message.hold_to_move = True
        message.hold_reverse_available = True
        message.decrease_direction_base = SimpleNamespace(x=0.0, y=0.0, z=1.0)
        bridge._on_traction(message)
        traction = bridge.snapshot()["traction"]
        self.assertEqual(traction["decrease_direction_base"], [0.0, 0.0, 1.0])
        self.assertTrue(traction["hold_reverse_available"])
        self.assertIsNone(traction["hold_recorded_direction_base"])
        self.assertTrue(bridge.hold_feedback().reverse_available)

    def test_target_limit_parameter_is_confirmed_by_manager(self):
        bridge = RosBridge()
        bridge._started = True
        bridge._node = object()
        client = Mock()
        client.srv_type.Request = SimpleNamespace
        bridge._clients["set_target_force_limit"] = client
        interface = SimpleNamespace(
            Parameter=SimpleNamespace, ParameterValue=SimpleNamespace,
            ParameterType=SimpleNamespace(PARAMETER_DOUBLE=3),
        )
        with (
            patch.dict("sys.modules", {"rcl_interfaces.msg": interface}),
            patch.object(bridge, "_wait_for_future", return_value=SimpleNamespace(
                result=SimpleNamespace(successful=True, reason="")
            )),
        ):
            bridge.set_target_force_limit(155)
        request = client.call_async.call_args.args[0]
        self.assertEqual("target_force_max_n", request.parameters[0].name)
        self.assertEqual(155.0, request.parameters[0].value.double_value)
        self.assertEqual(3, request.parameters[0].value.type)
        with (
            patch.dict("sys.modules", {"rcl_interfaces.msg": interface}),
            patch.object(bridge, "_wait_for_future", return_value=SimpleNamespace(
                result=SimpleNamespace(successful=False, reason="motion is active")
            )),
            self.assertRaisesRegex(RosBridgeError, "motion is active"),
        ):
            bridge.set_target_force_limit(170)

    def test_snapshot_is_safe_before_ros_start(self):
        with patch("backend.ros_bridge.time.monotonic", return_value=1.0):
            snapshot = RosBridge().snapshot()
        self.assertFalse(snapshot["connected"])
        self.assertFalse(snapshot["traction"]["valid"])

    def test_hold_feedback_disarms_pedal_through_physical_teach_and_exit(self):
        bridge = RosBridge()
        bridge._started = True
        with patch("backend.ros_bridge.time.monotonic", return_value=1.0):
            bridge._on_joint_state(FakeJoint())
            status = FakeTraction()
            status.state = 1
            status.hold_to_move = True
            status.hold_direction = 0
            status.hold_reverse_available = True
            for message in ("实体拖动示教中", "等待示教退出后的静止反馈"):
                status.message = message
                bridge._on_traction(status)
                self.assertFalse(bridge.hold_feedback().healthy)
            status.message = "等待牵引"
            bridge._on_traction(status)
            self.assertTrue(bridge.hold_feedback().permits(-1))

    def test_feedback_clock_is_sampled_after_a_newer_callback_wins_the_lock(self):
        bridge = RosBridge()
        bridge._started = True
        bridge._fr5 = {"valid": True}
        bridge._traction = {"hold_to_move": True, "calibrated": True, "ready": True, "state": 1,
                            "hold_direction": 0}
        clock = 1.0

        class CallbackFirst:
            def __enter__(self):
                nonlocal clock
                clock += 0.01
                bridge._last_joint_at = bridge._last_traction_at = clock

            def __exit__(self, *_):
                pass

        bridge._lock = CallbackFirst()
        with patch("backend.ros_bridge.time.monotonic", side_effect=lambda: clock):
            self.assertTrue(bridge.hold_feedback().healthy)
            self.assertTrue(bridge.snapshot()["traction"]["hold_input_feedback_healthy"])


if __name__ == "__main__":
    unittest.main()
