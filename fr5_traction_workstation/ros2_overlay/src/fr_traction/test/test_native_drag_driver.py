"""Exercise driver motion handoff without connecting to a real FR5."""

import ast
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

spec = importlib.util.spec_from_file_location(
    "fr5_direct_driver_node",
    Path(__file__).resolve().parents[1] / "scripts" / "fr5_direct_driver_node.py",
)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
Fr5DirectDriver = module.Fr5DirectDriver


class FakeLogger:
    def __init__(self):
        self.messages = []

    def info(self, message):
        self.messages.append(message)

    def warning(self, message):
        self.messages.append(message)

    def error(self, message):
        self.messages.append(message)


class OldSdk:
    def __init__(self):
        self.drag_state = 0
        self.auto_flags = []
        self.calls = []
        self.references = []
        self.servo_end_calls = 0
        self.servo_start_calls = 0
        self.robot_state_pkg = SimpleNamespace(
            frame_cnt=1,
            EmergencyStop=0,
            rbtEnableState=1,
            robot_mode=1,
            ft_sensor_active=1,
            main_code=0,
            sub_code=0,
        )

    def ServoMoveEnd(self):
        self.servo_end_calls += 1
        return 0

    def ServoMoveStart(self):
        self.servo_start_calls += 1
        return 0

    def FT_SetRCS(self, ref, coord):
        self.references.append((ref, list(coord)))
        return 0

    def SetForceSensorDragAutoFlag(self, status):
        self.auto_flags.append(status)
        return 0

    def EndForceDragControl(
        self, status, adaptive, interference, mass, damping, stiffness,
        threshold, maximum_force, maximum_speed,
    ):
        self.calls.append((status, list(threshold), maximum_speed))
        self.drag_state = status
        return 0

    def GetForceAndTorqueDragState(self):
        return 0, self.drag_state, 0


class NewSdk(OldSdk):
    def EndForceDragControl(
        self, status, adaptive, interference, singularity, collision,
        mass, damping, stiffness, threshold, maximum_force, maximum_speed,
    ):
        self.calls.append((status, list(threshold), maximum_speed))
        self.drag_state = status
        return 0


class StopFailureSdk(OldSdk):
    def EndForceDragControl(
        self, status, adaptive, interference, mass, damping, stiffness,
        threshold, maximum_force, maximum_speed,
    ):
        if status == 0:
            return 1
        return super().EndForceDragControl(
            status, adaptive, interference, mass, damping, stiffness,
            threshold, maximum_force, maximum_speed,
        )


def fake_driver(sdk, raw_force):
    driver = SimpleNamespace(
        _robot=sdk,
        _native_drag_mass=[8.0, 8.0, 8.0, 0.5, 0.5, 0.1],
        _native_drag_damping=[120.0, 120.0, 120.0, 5.0, 5.0, 1.0],
        _native_drag_stiffness=[0.0] * 6,
        _native_drag_threshold=[5.0] * 6,
        _native_drag_max_force_n=50.0,
        _native_drag_max_joint_speed_deg_s=50.0,
        _native_drag_start_confirm_timeout_s=2.0,
        _last_native_drag_status=None,
        _startup_rpc_timeout_s=10.0,
        _native_drag_active=False,
        _servo_cleanup_pending=False,
        _motion_recovery_generation=0,
        _motion_recovery_active=False,
        _motion_recovery_velocity=[0.0, 0.0, 0.0],
        _native_drag_tool_xy_flip=True,
        _force_reference_custom_active=False,
        _servo_enabled=False,
        _return_active=False,
        _auto_tension_active=False,
        _hardware_fault_latched=False,
        _hardware_emergency_latched=False,
        _latest_pose=[0.0] * 6,
        _latest_joints=[0.0] * 6,
        _latest_joint_speeds=[0.0] * 6,
        _latest_wrench=list(raw_force),
        _traction_mode=module.TractionCommand.DISABLED,
        _command_timeout=0.25,
        _direction_search_started_at=None,
        _direction_search_start_pose=None,
        _direction_search_stopped=False,
        _direction_search_max_travel_m=0.30,
        _direction_search_max_duration_s=5.0,
        _last_realtime_state_at=module.time.monotonic(),
        _realtime_state_timeout_s=0.5,
    )
    logger = FakeLogger()
    driver.get_logger = lambda: logger
    driver.get_clock = lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=100_000_000_000)
    )
    driver._switch_lists = Fr5DirectDriver._switch_lists
    driver._reset_command_proxy = lambda timeout_s=None: None

    def hardware_command(command, *args):
        if command == "Mode":
            sdk.robot_state_pkg.robot_mode = args[0]
            sdk.robot_state_pkg.frame_cnt += 1
            if args[0] == 1:
                sdk.robot_state_pkg.rbtEnableState = 0
        if command == "RobotEnable":
            sdk.robot_state_pkg.rbtEnableState = args[0]
            sdk.robot_state_pkg.frame_cnt += 1
        return 0, ""

    driver._run_hardware_command = hardware_command
    driver._publish_health = lambda healthy: None
    driver._set_native_drag = lambda enabled: Fr5DirectDriver._set_native_drag(driver, enabled)
    driver._end_servo = lambda context: Fr5DirectDriver._end_servo(driver, context)
    driver._robot_motion_readiness_error = lambda expected_mode=None, require_enabled=True: (
        Fr5DirectDriver._robot_motion_readiness_error(
            driver, expected_mode, require_enabled
        )
    )
    driver._select_motion_mode = lambda mode, force=False: (
        Fr5DirectDriver._select_motion_mode(driver, mode, force)
    )
    driver._ensure_enabled_for_motion = lambda mode: (
        Fr5DirectDriver._ensure_enabled_for_motion(driver, mode)
    )
    driver._set_drag_force_reference = lambda custom: (
        Fr5DirectDriver._set_drag_force_reference(driver, custom)
    )
    driver._native_drag_state = lambda: Fr5DirectDriver._native_drag_state(driver)
    driver._native_drag_diagnostics = lambda: (
        Fr5DirectDriver._native_drag_diagnostics(driver)
    )
    driver._wait_native_drag_state = lambda expected: (
        Fr5DirectDriver._wait_native_drag_state(driver, expected)
    )
    driver._stop_native_drag_best_effort = lambda context: (
        Fr5DirectDriver._stop_native_drag_best_effort(driver, context)
    )
    driver._disable_after_failed_native_stop = lambda context: (
        Fr5DirectDriver._disable_after_failed_native_stop(driver, context)
    )
    driver._limit_direction_search = lambda linear, now: (
        Fr5DirectDriver._limit_direction_search(driver, linear, now)
    )
    return driver


def test_driver_does_not_expose_zero_or_position_return_services():
    # Check the public ROS contract without constructing a Node or SDK owner.
    source = Path(spec.origin).read_text(encoding="utf-8")
    service_names = {
        call.args[1].value
        for call in ast.walk(ast.parse(source))
        if isinstance(call, ast.Call)
        and isinstance(call.func, ast.Attribute)
        and call.func.attr == "create_service"
        and len(call.args) >= 2
        and isinstance(call.args[1], ast.Constant)
    }
    assert "/traction/native_drag_start" in service_names
    assert not service_names.intersection({
        "/traction/set_zero_pose",
        "/traction/return_zero_pose",
        "/traction/return_pretraction_pose",
    })


def mode_command(mode):
    command = module.TractionCommand()
    command.mode = mode
    command.header.stamp.sec = 100
    command.header.frame_id = "base_link"
    return command


def motion_driver(mode, velocity):
    driver = fake_driver(OldSdk(), [0.0] * 6)
    driver._servo_enabled = True
    driver._traction_mode = mode
    driver._twist = module.Twist()
    driver._twist.linear.x, driver._twist.linear.y, driver._twist.linear.z = velocity
    driver._last_command_at = 100.0
    driver._last_motion_at = 99.99
    driver._next_motion_at = 0.0
    driver._motion_period_s = 0.01
    driver._cartesian_target_pose = None
    driver._max_servo_tracking_error_mm = 5.0
    driver._command_timeout = 0.25
    driver._max_speed = 0.05
    driver._direction_search_max_speed = 0.12
    driver._base_servo_sign = 1.0
    driver.motion_commands = []
    driver._servo_cart = lambda coordinate_mode, increment: (
        driver.motion_commands.append((coordinate_mode, increment)) or 0
    )
    return driver


def test_driver_accepts_unloading_and_direction_search_command_modes():
    driver = fake_driver(OldSdk(), [0.0] * 6)
    for mode in (module.TractionCommand.UNLOADING, module.TractionCommand.DIRECTION_SEARCH):
        Fr5DirectDriver._on_traction_command(driver, mode_command(mode))
        assert driver._traction_mode == mode


def test_direction_search_profile_peak_passes_without_traction_speed_clipping():
    driver = motion_driver(module.TractionCommand.DIRECTION_SEARCH, [0.0, 0.0, -0.1125])

    Fr5DirectDriver._send_motion(driver, 100.0, 0.01)

    coordinate_mode, increment = driver.motion_commands[-1]
    assert coordinate_mode == 0
    assert math.isclose(increment[2], -1.125, abs_tol=1e-9)
    assert increment[:2] == [0.0, 0.0]
    assert increment[3:] == [0.0, 0.0, 0.0]


def test_direction_search_still_bounds_vector_speed_at_its_own_limit():
    driver = motion_driver(module.TractionCommand.DIRECTION_SEARCH, [0.4, 0.4, 0.0])

    Fr5DirectDriver._send_motion(driver, 100.0, 0.01)

    _, increment = driver.motion_commands[-1]
    assert math.isclose(math.hypot(*increment[:3]), 1.2, abs_tol=1e-9)


def test_unloading_and_positioning_keep_normal_speed_bound_and_base_sign():
    for mode in (module.TractionCommand.UNLOADING, module.TractionCommand.POSITIONING):
        driver = motion_driver(mode, [0.0, 0.0, 0.28])
        driver._base_servo_sign = -1.0

        Fr5DirectDriver._send_motion(driver, 100.0, 0.01)

        coordinate_mode, increment = driver.motion_commands[-1]
        assert coordinate_mode == 0
        assert math.isclose(increment[2], -0.5, abs_tol=1e-9)


def test_direction_search_stale_velocity_is_zero_even_with_higher_speed_limit():
    driver = motion_driver(module.TractionCommand.DIRECTION_SEARCH, [0.0, 0.0, -0.28])
    driver._last_command_at = 99.0

    Fr5DirectDriver._send_motion(driver, 100.0, 0.01)

    assert driver.motion_commands[-1] == (0, [0.0] * 6)


def test_native_drag_never_receives_host_search_packets():
    driver = motion_driver(module.TractionCommand.DIRECTION_SEARCH, [0.0, 0.0, -0.28])
    driver._native_drag_active = True

    Fr5DirectDriver._send_motion(driver, 100.0, 0.01)

    assert driver.motion_commands == []


def test_direction_search_stops_at_five_seconds_and_repeated_commands_cannot_extend_it():
    driver = motion_driver(module.TractionCommand.DIRECTION_SEARCH, [0.0, 0.0, -0.28])
    command = mode_command(module.TractionCommand.DIRECTION_SEARCH)
    Fr5DirectDriver._send_motion(driver, 100.0, 0.01)

    for now in (100.5, 101.0, 104.0, 105.0, 105.1):
        Fr5DirectDriver._on_traction_command(driver, command)
        driver._last_command_at = now
        Fr5DirectDriver._send_motion(driver, now, 0.01)

    assert driver._direction_search_started_at == 100.0
    assert driver._direction_search_stopped
    assert driver.motion_commands[-2:] == [(0, [0.0] * 6), (0, [0.0] * 6)]


def test_direction_search_stops_at_actual_tcp_travel_and_stays_stopped_after_pose_returns():
    driver = motion_driver(module.TractionCommand.DIRECTION_SEARCH, [0.0, 0.0, -0.28])
    Fr5DirectDriver._send_motion(driver, 100.0, 0.01)
    driver._latest_pose = [0.0, 0.0, -300.0, 0.0, 0.0, 0.0]

    Fr5DirectDriver._send_motion(driver, 100.01, 0.01)
    assert driver._direction_search_stopped
    assert driver.motion_commands[-1] == (0, driver._latest_pose)
    driver._latest_pose = [0.0] * 6
    Fr5DirectDriver._send_motion(driver, 100.02, 0.01)
    assert driver.motion_commands[-1] == (0, [0.0] * 6)


def test_direction_search_guard_starts_only_on_first_nonzero_fresh_velocity():
    driver = motion_driver(module.TractionCommand.DIRECTION_SEARCH, [0.0, 0.0, 0.0])
    Fr5DirectDriver._send_motion(driver, 100.0, 0.01)
    assert driver._direction_search_started_at is None
    driver._twist.linear.z = -0.28
    driver._last_command_at = 105.0

    Fr5DirectDriver._send_motion(driver, 105.0, 0.01)

    assert driver._direction_search_started_at == 105.0
    assert driver.motion_commands[-1][1][2] < 0.0


def test_search_pause_preserves_guard_and_disabled_immediately_clears_velocity():
    driver = motion_driver(module.TractionCommand.DIRECTION_SEARCH, [0.0, 0.0, -0.28])
    Fr5DirectDriver._send_motion(driver, 100.0, 0.01)
    driver._direction_search_stopped = True

    Fr5DirectDriver._on_traction_command(
        driver, mode_command(module.TractionCommand.DISABLED)
    )

    assert driver._twist.linear.z == 0.0
    assert driver._last_command_at == 0.0
    assert driver._direction_search_started_at == 100.0
    assert driver._direction_search_stopped
    Fr5DirectDriver._on_traction_command(
        driver, mode_command(module.TractionCommand.DIRECTION_SEARCH)
    )
    driver._twist.linear.z = -0.28
    driver._last_command_at = 101.0
    Fr5DirectDriver._send_motion(driver, 101.0, 0.01)
    assert driver._direction_search_started_at == 100.0
    assert driver.motion_commands[-1] == (0, driver._latest_pose)


def test_disabled_mode_rejects_even_a_fresh_late_velocity_packet():
    driver = motion_driver(module.TractionCommand.DISABLED, [0.0, 0.0, -0.28])

    Fr5DirectDriver._send_motion(driver, 100.0, 0.01)

    assert driver.motion_commands[-1] == (0, [0.0] * 6)


@pytest.mark.parametrize("pose", [None, [math.nan, 0.0, 0.0, 0.0, 0.0, 0.0]])
def test_direction_search_rejects_missing_or_invalid_tcp_feedback(pose):
    driver = motion_driver(module.TractionCommand.DIRECTION_SEARCH, [0.0, 0.0, -0.28])
    driver._latest_pose = pose

    with pytest.raises(RuntimeError, match="TCP feedback"):
        Fr5DirectDriver._send_motion(driver, 100.0, 0.01)

    assert driver.motion_commands == []


@pytest.mark.parametrize("name,default,maximum", [
    ("direction_search_max_speed_mps", 0.12, 0.12),
    ("direction_search_max_travel_m", 0.30, 0.30),
    ("direction_search_max_duration_s", 5.0, 5.0),
])
def test_direction_search_configuration_cannot_disable_or_enlarge_driver_bounds(
    name, default, maximum,
):
    for value in (0.0, -1.0, math.nan, math.inf, maximum + 0.01):
        driver = SimpleNamespace(
            declare_parameter=lambda name, default, configured=value: SimpleNamespace(
                value=configured
            )
        )
        with pytest.raises(ValueError, match=name):
            Fr5DirectDriver._bounded_positive_parameter(driver, name, default, maximum)
    driver = SimpleNamespace(
        declare_parameter=lambda name, default: SimpleNamespace(value=default)
    )
    assert Fr5DirectDriver._bounded_positive_parameter(driver, name, default, maximum) == default


def test_old_sdk_uses_vendor_threshold_independent_of_raw_idle_bias():
    sdk = OldSdk()
    driver = fake_driver(sdk, [1.5, -2.7, 0.2, 0.0, 0.0, 0.0])
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    assert sdk.auto_flags == [0]
    assert sdk.calls[0][1][:3] == [5.0, 5.0, 5.0]
    assert sdk.drag_state == 1
    assert sdk.references == [(2, [0.0, 0.0, 0.0, 0.0, 0.0, 180.0])]
    Fr5DirectDriver._on_native_drag_stop(driver, None, response)
    assert response.success
    assert sdk.drag_state == 0
    assert not driver._native_drag_active
    assert sdk.references[-1] == (1, [0.0] * 6)


def test_new_sdk_accepts_extra_controller_flags():
    sdk = NewSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    assert sdk.calls[0][1][:3] == [5.0, 5.0, 5.0]


def drag_clock(monkeypatch, driver, fresh_feedback=True):
    now = [module.time.monotonic()]

    def sleep(seconds):
        now[0] += seconds
        if fresh_feedback:
            driver._last_realtime_state_at = now[0]

    monkeypatch.setattr(
        module, "time", SimpleNamespace(monotonic=lambda: now[0], sleep=sleep)
    )
    return now


def test_delayed_drag_activation_is_confirmed_without_resending_start(monkeypatch):
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    now = drag_clock(monkeypatch, driver)
    ready_at = now[0] + 0.8
    sdk.GetForceAndTorqueDragState = lambda: (
        0, int(sdk.drag_state == 1 and now[0] >= ready_at), 0
    )
    response = SimpleNamespace(success=False, message="")

    Fr5DirectDriver._on_native_drag_start(driver, None, response)

    assert response.success
    assert now[0] >= ready_at
    assert [call[0] for call in sdk.calls] == [1]
    assert driver._native_drag_active


def test_unconfirmed_drag_times_out_with_status_and_closes_before_frame_restore(monkeypatch):
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    now = drag_clock(monkeypatch, driver)
    started = now[0]
    sdk.GetForceAndTorqueDragState = lambda: (0, 0, 0)
    restore = sdk.FT_SetRCS

    def set_reference(ref, coord):
        if ref == 1:
            assert [call[0] for call in sdk.calls] == [1, 0]
            assert sdk.drag_state == 0
        return restore(ref, coord)

    sdk.FT_SetRCS = set_reference
    response = SimpleNamespace(success=False, message="")

    Fr5DirectDriver._on_native_drag_start(driver, None, response)

    assert not response.success
    assert 2.0 <= now[0] - started < 2.01
    assert "dragState=0" in response.message
    assert "sixDimensionalDragState=0" in response.message
    assert "main_code=0" in response.message
    assert not driver._native_drag_active
    assert not driver._hardware_emergency_latched
    assert not driver._force_reference_custom_active


class LostStartReplySdk(OldSdk):
    def EndForceDragControl(self, *args):
        code = super().EndForceDragControl(*args)
        if args[0] == 1:
            raise TimeoutError("start reply lost after controller enabled drag")
        return code


def test_lost_start_reply_still_sends_and_confirms_drag_off():
    sdk = LostStartReplySdk()
    driver = fake_driver(sdk, [0.0] * 6)
    response = SimpleNamespace(success=False, message="")

    Fr5DirectDriver._on_native_drag_start(driver, None, response)

    assert not response.success
    assert "start reply lost" in response.message
    assert [call[0] for call in sdk.calls] == [1, 0]
    assert sdk.drag_state == 0
    assert not driver._native_drag_active
    assert not driver._force_reference_custom_active


def test_lost_start_reply_and_failed_stop_disable_robot():
    class FailedCleanup(LostStartReplySdk):
        def EndForceDragControl(self, *args):
            if args[0] == 0:
                return 42
            return super().EndForceDragControl(*args)

    sdk = FailedCleanup()
    driver = fake_driver(sdk, [0.0] * 6)
    commands = []
    original_command = driver._run_hardware_command
    driver._run_hardware_command = lambda command, *args: (
        commands.append((command, args)) or original_command(command, *args)
    )
    response = SimpleNamespace(success=False, message="")

    Fr5DirectDriver._on_native_drag_start(driver, None, response)

    assert not response.success
    assert driver._hardware_emergency_latched
    assert driver._hardware_fault_latched
    assert commands == [("StopMotion", ()), ("RobotEnable", (0,))]
    assert driver._force_reference_custom_active


def test_drag_confirmation_rejects_controller_error_even_with_on_flag(monkeypatch):
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    drag_clock(monkeypatch, driver)

    def status():
        sdk.robot_state_pkg.main_code = 123
        sdk.robot_state_pkg.sub_code = 7
        return 0, sdk.drag_state, 0

    sdk.GetForceAndTorqueDragState = status
    response = SimpleNamespace(success=False, message="")

    Fr5DirectDriver._on_native_drag_start(driver, None, response)

    assert not response.success
    assert "123/7" in response.message
    assert [call[0] for call in sdk.calls] == [1, 0]


def test_drag_confirmation_rejects_feedback_loss_while_waiting(monkeypatch):
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    now = drag_clock(monkeypatch, driver, fresh_feedback=False)
    started = now[0]
    sdk.GetForceAndTorqueDragState = lambda: (0, 0, 0)
    response = SimpleNamespace(success=False, message="")

    Fr5DirectDriver._on_native_drag_start(driver, None, response)

    assert not response.success
    assert "stale" in response.message
    assert now[0] - started < driver._native_drag_start_confirm_timeout_s
    assert [call[0] for call in sdk.calls] == [1, 0]


def test_unconfirmed_stop_keeps_short_deadline_and_disables_robot(monkeypatch):
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    now = drag_clock(monkeypatch, driver)
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    sdk.GetForceAndTorqueDragState = lambda: (0, 1, 0)
    started = now[0]

    Fr5DirectDriver._on_native_drag_stop(driver, None, response)

    assert not response.success
    assert 0.39 <= now[0] - started < 0.41
    assert driver._hardware_fault_latched
    assert driver._hardware_emergency_latched
    assert sdk.robot_state_pkg.rbtEnableState == 0
    # Never restore a force frame while native drag could still be ON.
    assert driver._force_reference_custom_active


def test_status_rpc_error_is_preserved_and_does_not_report_success():
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    sdk.GetForceAndTorqueDragState = lambda: 64 if sdk.drag_state else (0, 0, 0)
    response = SimpleNamespace(success=False, message="")

    Fr5DirectDriver._on_native_drag_start(driver, None, response)

    assert not response.success
    assert "status failed: 64" in response.message
    assert "drag_status=64" in response.message
    assert [call[0] for call in sdk.calls] == [1, 0]
    assert not driver._force_reference_custom_active


def test_second_drag_mode_flag_does_not_confirm_native_drag(monkeypatch):
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    drag_clock(monkeypatch, driver)
    sdk.GetForceAndTorqueDragState = lambda: (0, 0, 1) if sdk.drag_state else (0, 0, 0)
    response = SimpleNamespace(success=False, message="")

    Fr5DirectDriver._on_native_drag_start(driver, None, response)

    assert not response.success
    assert "sixDimensionalDragState=1" in response.message
    assert [call[0] for call in sdk.calls] == [1, 0]


def test_raw_sensor_payload_does_not_fault_drag_at_start():
    sdk = OldSdk()
    driver = fake_driver(sdk, [12.0, -9.0, 0.0, 0.0, 0.0, 0.0])
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    assert sdk.calls[0][1][:3] == [5.0, 5.0, 5.0]
    assert sdk.drag_state == 1


def test_nonfinite_sensor_data_still_rejects_drag():
    sdk = OldSdk()
    driver = fake_driver(sdk, [math.nan, 0.0, 0.0, 0.0, 0.0, 0.0])
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert not response.success
    assert not sdk.calls


def test_failed_native_stop_disables_robot_instead_of_reporting_ready():
    sdk = StopFailureSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    response = SimpleNamespace(success=False, message="")
    hardware_commands = []
    original_command = driver._run_hardware_command
    driver._run_hardware_command = lambda command, *args: (
        hardware_commands.append((command, args)) or original_command(command, *args)
    )
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    Fr5DirectDriver._on_native_drag_stop(driver, None, response)
    assert not response.success
    assert driver._hardware_emergency_latched
    assert ("RobotEnable", (0,)) in hardware_commands


def test_drag_reference_rotation_preserves_tool_z_and_base_feedback():
    convert = module._custom_drag_wrench_to_base
    assert convert([1.0, 2.0, 3.0, 4.0, 5.0, 6.0], [0.0] * 6) == [
        -1.0, -2.0, 3.0, -4.0, -5.0, 6.0,
    ]
    rotated = convert([1.0, 2.0, 3.0, 4.0, 5.0, 6.0], [0, 0, 0, 0, 0, 90])
    assert all(abs(a - b) < 1e-9 for a, b in zip(rotated, [2, -1, 3, 5, -4, 6]))


def test_reference_switch_failure_rejects_drag_and_attempts_base_restore():
    class RejectCustomReference(OldSdk):
        def FT_SetRCS(self, ref, coord):
            super().FT_SetRCS(ref, coord)
            return 42 if ref == 2 else 0

    sdk = RejectCustomReference()
    driver = fake_driver(sdk, [0.0] * 6)
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert not response.success
    assert sdk.drag_state == 0
    assert [ref for ref, _ in sdk.references] == [2, 1]
    assert sdk.auto_flags == [0]
    assert not driver._force_reference_custom_active


def test_disabling_xy_flip_keeps_existing_base_reference():
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    driver._native_drag_tool_xy_flip = False
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    assert sdk.references == []
    Fr5DirectDriver._on_native_drag_stop(driver, None, response)
    assert response.success
    assert sdk.references == []


def test_base_restore_failure_reports_error_and_latches_stop():
    class RejectBaseReference(OldSdk):
        def FT_SetRCS(self, ref, coord):
            super().FT_SetRCS(ref, coord)
            return 43 if ref == 1 else 0

    sdk = RejectBaseReference()
    driver = fake_driver(sdk, [0.0] * 6)
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    Fr5DirectDriver._on_native_drag_stop(driver, None, response)
    assert not response.success
    assert driver._hardware_emergency_latched
    assert driver._force_reference_custom_active


def test_emergency_recovery_closes_interrupted_servo_before_restarting_drag():
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    driver._servo_enabled = True
    driver._servo_cleanup_pending = True
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_hardware_emergency_stop(driver, None, response)
    assert response.success
    assert driver._servo_cleanup_pending
    assert not driver._servo_enabled
    Fr5DirectDriver._on_hardware_emergency_recover(driver, None, response)
    assert response.success
    assert sdk.servo_end_calls == 1
    assert not driver._servo_cleanup_pending
    assert sdk.robot_state_pkg.robot_mode == 1
    assert sdk.robot_state_pkg.rbtEnableState == 0
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    assert sdk.robot_state_pkg.robot_mode == 1
    assert sdk.robot_state_pkg.rbtEnableState == 0
    assert sdk.drag_state == 1
    assert sdk.auto_flags == [0]
    Fr5DirectDriver._on_hardware_emergency_stop(driver, None, response)
    assert response.success
    assert sdk.drag_state == 0
    assert sdk.auto_flags == [0]


def test_servo_traction_and_next_native_drag_handoff_to_manual_mode():
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    activate = SimpleNamespace(
        activate_controllers=["cartesian_velocity_controller"],
        start_controllers=[], deactivate_controllers=[], stop_controllers=[],
    )
    switch_response = SimpleNamespace(ok=False)
    Fr5DirectDriver._on_switch(driver, activate, switch_response)
    assert switch_response.ok
    assert sdk.robot_state_pkg.robot_mode == 0
    assert sdk.servo_start_calls == 1
    deactivate = SimpleNamespace(
        activate_controllers=[], start_controllers=[],
        deactivate_controllers=["cartesian_velocity_controller"], stop_controllers=[],
    )
    Fr5DirectDriver._on_switch(driver, deactivate, switch_response)
    assert switch_response.ok
    assert sdk.servo_end_calls == 1
    drag_response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, drag_response)
    assert drag_response.success
    assert sdk.robot_state_pkg.robot_mode == 1
    assert sdk.robot_state_pkg.rbtEnableState == 0


def test_cartesian_start_enables_only_after_leaving_disabled_manual_mode():
    sdk = OldSdk()
    sdk.robot_state_pkg.rbtEnableState = 0
    driver = fake_driver(sdk, [0.0] * 6)
    activate = SimpleNamespace(
        activate_controllers=["cartesian_velocity_controller"],
        start_controllers=[], deactivate_controllers=[], stop_controllers=[],
    )
    response = SimpleNamespace(ok=False)
    Fr5DirectDriver._on_switch(driver, activate, response)
    assert response.ok
    assert sdk.robot_state_pkg.robot_mode == 0
    assert sdk.robot_state_pkg.rbtEnableState == 1
    assert sdk.servo_start_calls == 1


def test_cartesian_start_never_opens_servo_when_enable_fails():
    sdk = OldSdk()
    sdk.robot_state_pkg.rbtEnableState = 0
    driver = fake_driver(sdk, [0.0] * 6)
    original_command = driver._run_hardware_command
    driver._run_hardware_command = lambda command, *args: (
        (42, "") if command == "RobotEnable" else original_command(command, *args)
    )
    activate = SimpleNamespace(
        activate_controllers=["cartesian_velocity_controller"],
        start_controllers=[], deactivate_controllers=[], stop_controllers=[],
    )
    response = SimpleNamespace(ok=True)
    Fr5DirectDriver._on_switch(driver, activate, response)
    assert not response.ok
    assert sdk.servo_start_calls == 0


@pytest.mark.parametrize("stop_code", [0, 14])
def test_missing_cartesian_start_reply_cleans_up_possible_active_servo(stop_code):
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    fallback = []

    def lost_start_reply():
        assert driver._servo_cleanup_pending
        raise TimeoutError("ServoMoveStart reply lost")

    def stop_servo():
        sdk.servo_end_calls += 1
        return stop_code

    sdk.ServoMoveStart = lost_start_reply
    sdk.ServoMoveEnd = stop_servo
    driver._disable_after_failed_servo_stop = lambda context: fallback.append(context)
    request = SimpleNamespace(
        activate_controllers=["cartesian_velocity_controller"], start_controllers=[],
        deactivate_controllers=[], stop_controllers=[],
    )
    response = Fr5DirectDriver._on_switch(driver, request, SimpleNamespace(ok=True))
    assert not response.ok
    assert not driver._servo_enabled
    if stop_code == 0:
        assert sdk.servo_end_calls == 1
        assert not driver._servo_cleanup_pending
        assert fallback == []
    else:
        assert sdk.servo_end_calls == 2
        assert driver._servo_cleanup_pending
        assert fallback == ["unconfirmed ServoMoveStart"]


def test_recovery_forces_manual_command_even_with_stale_manual_feedback():
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    driver._hardware_emergency_latched = True
    original_command = driver._run_hardware_command
    commands = []

    def delayed_mode_feedback(command, *args):
        commands.append((command, args))
        if command == "Mode" and args == (0,):
            # The realtime packet can still show manual after Mode(0) returns.
            return 0, ""
        return original_command(command, *args)

    driver._run_hardware_command = delayed_mode_feedback
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_hardware_emergency_recover(driver, None, response)
    assert response.success
    assert ("Mode", (1,)) in commands
    assert sdk.robot_state_pkg.robot_mode == 1


def test_recovery_accepts_green_manual_mode_without_pendant_enable():
    sdk = OldSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    driver._hardware_emergency_latched = True
    original_command = driver._run_hardware_command
    commands = []

    def manual_enable_requires_pendant(command, *args):
        commands.append((command, args))
        if command == "RobotEnable" and args == (1,) and sdk.robot_state_pkg.robot_mode == 1:
            return 42, "manual enabling switch is not held"
        return original_command(command, *args)

    driver._run_hardware_command = manual_enable_requires_pendant
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_hardware_emergency_recover(driver, None, response)
    assert response.success
    assert not driver._hardware_emergency_latched
    assert sdk.robot_state_pkg.robot_mode == 1
    assert sdk.robot_state_pkg.rbtEnableState == 0
    assert commands[-1] == ("Mode", (1,))


def test_failed_servo_cleanup_keeps_emergency_latched():
    class FailingServoEndSdk(OldSdk):
        def ServoMoveEnd(self):
            self.servo_end_calls += 1
            return 42

    sdk = FailingServoEndSdk()
    driver = fake_driver(sdk, [0.0] * 6)
    driver._servo_cleanup_pending = True
    driver._hardware_emergency_latched = True
    commands = []
    driver._run_hardware_command = lambda command, *args: (
        commands.append((command, args)) or (0, "")
    )
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_hardware_emergency_recover(driver, None, response)
    assert not response.success
    assert driver._hardware_emergency_latched
    assert driver._servo_cleanup_pending
    assert ("RobotEnable", (0,)) in commands
    assert ("RobotEnable", (1,)) not in commands


def test_recovery_stops_after_command_channel_timeout():
    driver = fake_driver(OldSdk(), [0.0] * 6)
    driver._servo_cleanup_pending = True
    driver._hardware_emergency_latched = True
    commands = []

    def hardware_command(command, *args):
        commands.append((command, args))
        return None, "timed out"

    driver._run_hardware_command = hardware_command
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_hardware_emergency_recover(driver, None, response)
    assert not response.success
    assert driver._hardware_emergency_latched
    assert driver._servo_cleanup_pending
    assert commands == [("ResetAllError", ())]
    assert "20003" in response.message
    assert "伺服停止仍未确认" in response.message


def test_drag_start_selects_manual_mode_without_requiring_enable():
    sdk = OldSdk()
    sdk.robot_state_pkg.robot_mode = 0
    sdk.robot_state_pkg.rbtEnableState = 0
    driver = fake_driver(sdk, [0.0] * 6)
    commands = []
    original_command = driver._run_hardware_command
    driver._run_hardware_command = lambda command, *args: (
        commands.append((command, args)) or original_command(command, *args)
    )
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    assert sdk.robot_state_pkg.robot_mode == 1
    assert sdk.robot_state_pkg.rbtEnableState == 0
    assert commands == [("Mode", (1,))]
    assert sdk.drag_state == 1


def test_drag_start_does_not_call_robot_enable():
    sdk = OldSdk()
    sdk.robot_state_pkg.robot_mode = 0
    sdk.robot_state_pkg.rbtEnableState = 0
    driver = fake_driver(sdk, [0.0] * 6)
    original_command = driver._run_hardware_command
    driver._run_hardware_command = lambda command, *args: (
        (42, "") if command == "RobotEnable" else original_command(command, *args)
    )
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    assert sdk.drag_state == 1


def test_recovery_reactivates_inactive_force_sensor_before_drag():
    sdk = OldSdk()
    sdk.robot_state_pkg.ft_sensor_active = 0
    driver = fake_driver(sdk, [0.0] * 6)
    driver._hardware_emergency_latched = True
    commands = []

    def hardware_command(command, *args):
        commands.append((command, args))
        if command == "Mode":
            sdk.robot_state_pkg.robot_mode = args[0]
            sdk.robot_state_pkg.frame_cnt += 1
            if args[0] == 1:
                sdk.robot_state_pkg.rbtEnableState = 0
        if command == "RobotEnable":
            sdk.robot_state_pkg.rbtEnableState = args[0]
            sdk.robot_state_pkg.frame_cnt += 1
        if command == "FT_Activate" and args == (1,):
            sdk.robot_state_pkg.ft_sensor_active = 1
        return 0, ""

    driver._run_hardware_command = hardware_command
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_hardware_emergency_recover(driver, None, response)
    assert response.success
    assert ("FT_Activate", (1,)) in commands
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
