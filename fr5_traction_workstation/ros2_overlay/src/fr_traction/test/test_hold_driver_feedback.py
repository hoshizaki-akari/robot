"""Fake-controller checks of hold motion and its feedback interlocks."""

from http.client import HTTPConnection, RemoteDisconnected
import socket
from types import MethodType, SimpleNamespace

import pytest
from test_absolute_servo_trajectory import Driver, driver_module, trajectory_driver


def test_rpc_transport_does_not_replay_after_disconnect(monkeypatch):
    transport = driver_module._TimeoutTransport(1.5)
    attempts = []

    def disconnect_after_send(*args):
        attempts.append(args)
        raise RemoteDisconnected("reply lost after send")

    monkeypatch.setattr(transport, "single_request", disconnect_after_send)
    with pytest.raises(RemoteDisconnected):
        transport.request("fr5:20003", "/RPC2", b"<methodCall/>")
    assert len(attempts) == 1


def test_rpc_transport_retires_half_closed_connection_before_sending():
    transport = driver_module._TimeoutTransport(1.5)
    host = "fr5:20003"
    old = HTTPConnection(host)
    local, peer = socket.socketpair()
    try:
        old.sock = local
        transport._connection = (host, old)
        peer.shutdown(socket.SHUT_WR)
        replacement = transport.make_connection(host)
        assert replacement is not old
        assert local.fileno() == -1
        assert replacement.timeout == 1.5
    finally:
        transport.close()
        local.close()
        peer.close()


def test_rpc_transport_identifies_connect_failure_before_sending(monkeypatch):
    transport = driver_module._TimeoutTransport(1.5)
    calls = []

    def timeout(_connection):
        calls.append(transport.stage)
        raise TimeoutError("connect timeout")

    monkeypatch.setattr(HTTPConnection, "connect", timeout)
    with pytest.raises(TimeoutError):
        transport.request("fr5:20003", "/RPC2", b"<methodCall/>")
    assert calls == ["TCP connect"]


@pytest.mark.parametrize("phase, recoverable", [("TCP connect", True), ("sending HTTP request", False),
                                                 ("response headers", False)])
def test_servo_classifies_only_pre_send_connect_timeout(phase, recoverable):
    driver = trajectory_driver()
    driver._command_transport = SimpleNamespace(stage=phase)
    driver._reset_command_proxy = lambda: None

    def timeout(*_, **__):
        raise TimeoutError("timed out")

    driver._robot = SimpleNamespace(ServoCart=timeout)
    with pytest.raises(RuntimeError) as error:
        Driver._servo_cart(driver, 0, [0.0] * 6)
    assert isinstance(error.value, driver_module._ServoConnectTimeout) == recoverable


@pytest.mark.parametrize("blocker", [None, "unconfirmed_stop", "cabinet_protection", "held", "moving"])
def test_command_link_recovery_releases_only_confirmed_clean_standstill(monkeypatch, blocker):
    driver, _ = hold_fixture(monkeypatch)
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(driver_module.time, "monotonic", lambda: clock.now)
    driver._recovery_blocked_at = 0.0
    driver._command_fault_at = 100.0
    driver._command_handoff_at = 101.0
    driver._command_still_since = None
    driver._servo_enabled = False
    driver._servo_stop_failed = False
    driver._servo_cleanup_pending = blocker == "unconfirmed_stop"
    driver._hold_intent_direction = int(blocker == "held")
    driver._physical_teach_reported = False
    driver._hardware_fault_latched = True
    driver._hardware_emergency_latched = True
    driver._hold_input_armed = True
    driver._force_reference_custom_active = False
    emitted = []
    driver._publish_health = lambda value: emitted.append(value)
    driver._command_link_recovered_pub = SimpleNamespace(publish=lambda _: emitted.append("recovered"))
    driver.get_logger = lambda: SimpleNamespace(info=lambda _: None)
    state = SimpleNamespace(
        EmergencyStop=0, main_code=0, sub_code=0, safety_stop0_state=0, safety_stop1_state=0,
        collisionState=0, robot_mode=1, robot_state=1, program_state=1, ft_sensor_active=1,
        actual_qd=(0.0,) * 6, actual_TCP_Speed=(3.0 if blocker == "moving" else 0.0,) * 6,
    )
    for i in range(12):
        clock.now = 101.1 + i * 0.1
        driver._recovery_frame = (clock.now - 0.01, state)
        if blocker == "cabinet_protection" and i == 2:
            driver._recovery_blocked_at = clock.now
        Driver._try_command_link_recovery(driver)
        if i < 10:
            assert emitted == []
    assert emitted == ([True, "recovered"] if blocker is None else [])
    assert driver._hardware_fault_latched == (blocker is not None)
    assert driver._hold_input_armed == (blocker is not None)


def test_connect_fault_stop_and_manual_handoff_start_automatic_recovery(monkeypatch):
    driver, _ = hold_fixture(monkeypatch)
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(driver_module.time, "monotonic", lambda: clock.now)
    state = SimpleNamespace(
        EmergencyStop=0, main_code=0, sub_code=0, safety_stop0_state=0, safety_stop1_state=0,
        collisionState=0, robot_mode=1, robot_state=1, program_state=1, ft_sensor_active=1,
        actual_qd=(0.0,) * 6, actual_TCP_Speed=(0.0,) * 6,
    )
    driver._robot = SimpleNamespace()
    driver._recovery_frame = (99.99, state)
    driver._recovery_blocked_at = 0.0
    driver._last_tick = 99.99
    driver._servo_cleanup_pending = False
    driver._servo_stop_failed = False
    driver._force_reference_custom_active = False
    driver._physical_teach_reported = False
    driver._stop_native_drag_best_effort = lambda _: 0
    driver._restore_manual_after_hold_stop = lambda **_: True
    driver.get_logger = lambda: SimpleNamespace(error=lambda _: None, info=lambda _: None)
    events = []
    driver._publish_health = events.append
    driver._command_link_recovered_pub = SimpleNamespace(publish=lambda _: events.append("recovered"))

    def timeout(*_):
        raise driver_module._ServoConnectTimeout("timed out before sending")

    driver._send_motion = timeout
    Driver._tick(driver)
    assert driver.servo_stops == ["motion fault"]
    assert driver._hardware_fault_latched
    assert driver._command_fault_at == 100.0
    driver._send_motion = lambda *_: None
    driver._hold_intent_direction = 0
    for i in range(12):
        clock.now = 100.1 + i * 0.1
        driver._recovery_frame = (clock.now - 0.01, state)
        Driver._tick(driver)
    assert events == [False, True, "recovered"]
    assert not driver._hardware_fault_latched and not driver._hold_input_armed


def hold_fixture(monkeypatch):
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(driver_module.time, "monotonic", lambda: clock.now)
    driver = trajectory_driver()
    driver._hold_to_move = True
    driver._hold_input_armed = True
    driver._hold_feedback_interrupted = False
    driver._hold_intent_direction = 1
    driver._hold_intent_at = clock.now
    driver._teach_drag_motion_blocked = False
    driver._traction_mode = driver_module._HOLD_JOG
    driver._twist.linear.x = 0.05
    driver.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0))
    driver.readiness, driver.servo_stops = [], []
    driver._end_servo = lambda context: driver.servo_stops.append(context) or 0
    driver._hold_feedback_pub = SimpleNamespace(publish=lambda value: driver.readiness.append(value.data))
    for method in (
        "_on_hold_intent", "_hold_intent_live", "_hold_feedback", "_hold_feedback_ready",
        "_stop_hold_on_invalid_feedback",
    ):
        setattr(driver, method, MethodType(getattr(Driver, method), driver))

    def tick(seconds=0.01, fresh_feedback=True):
        clock.now += seconds
        driver._last_command_at = clock.now
        if fresh_feedback:
            driver._hold_joint_frame = (clock.now, tuple(driver._latest_pose), (0.0,) * 6, (0.0,) * 6)
        Driver._send_motion(driver, clock.now, seconds)

    return driver, tick


def test_hold_moves_without_workstation_joint_settings_and_release_reanchors(monkeypatch):
    driver, tick = hold_fixture(monkeypatch)
    tick()
    assert driver.packets[-1][1][0] == pytest.approx(driver._latest_pose[0] + 0.5)
    driver._on_hold_intent(SimpleNamespace(data=0))
    driver._twist.linear.x = 0.05  # A late velocity cannot override a release.
    tick()
    assert driver.packets[-1][1] == driver._latest_pose


def test_motion_tick_accepts_coherent_feedback_published_after_it_started(monkeypatch):
    driver, _ = hold_fixture(monkeypatch)
    driver._hold_joint_frame = (100.01, (0.0,) * 6, (0.0,) * 6, (0.0,) * 6)
    monkeypatch.setattr(driver_module.time, "monotonic", lambda: 100.02)
    assert driver._hold_feedback(100.0) == driver._hold_joint_frame
    assert driver._hold_feedback(100.3) is None


def test_stale_feedback_ends_servo_and_requires_stop_confirmation(monkeypatch):
    driver, tick = hold_fixture(monkeypatch)
    tick()
    tick(seconds=0.26, fresh_feedback=False)
    assert len(driver.packets) == 1
    assert not driver._servo_enabled
    assert not driver._hold_input_armed
    assert driver.readiness == [False]
    assert len(driver.servo_stops) == 1
    tick()
    assert not driver._hold_feedback_ready(driver_module.time.monotonic())

    driver._servo_cleanup_pending = False
    driver._switch_lists = Driver._switch_lists
    request = SimpleNamespace(
        activate_controllers=[], start_controllers=[],
        deactivate_controllers=["cartesian_velocity_controller"], stop_controllers=[],
    )
    response = Driver._on_switch(driver, request, SimpleNamespace(ok=False))
    assert response.ok and driver._hold_feedback_ready(driver_module.time.monotonic())
    assert driver.readiness == [False, True]
    assert not driver._hold_input_armed


def test_fresh_same_direction_does_not_rearm_after_held_stream_expires(monkeypatch):
    driver, tick = hold_fixture(monkeypatch)
    tick()
    tick(seconds=0.21)
    assert not driver._hold_input_armed
    assert driver.packets[-1][1] == driver._latest_pose
    driver._on_hold_intent(SimpleNamespace(data=1))
    tick()
    assert driver.packets[-1][1] == driver._latest_pose


def test_cabinet_rejecting_servo_target_still_raises_motion_fault(monkeypatch):
    driver, tick = hold_fixture(monkeypatch)
    driver._servo_cart = lambda _mode, _target: 14
    with pytest.raises(RuntimeError, match="ServoCart traction failed: 14"):
        tick()


def test_sideways_tcp_motion_does_not_reset_hold_tracking_watchdog(monkeypatch):
    driver, tick = hold_fixture(monkeypatch)
    with pytest.raises(RuntimeError, match="less than 0.5 mm progress"):
        for _ in range(140):
            driver._latest_pose[1] += 0.03
            driver._hold_intent_at = driver_module.time.monotonic()
            tick()


def test_hold_accepts_startup_zero_and_rejects_legacy_mode(monkeypatch):
    driver, _ = hold_fixture(monkeypatch)
    command = driver_module.TractionCommand
    for mode in (command.DISABLED, command.DISABLED, command.POSITIONING):
        Driver._on_traction_command(driver, command(mode=mode))
        assert driver._traction_mode == command.DISABLED
        assert driver._twist.linear.x == 0.0


def stop_switch(driver):
    driver._servo_cleanup_pending = True
    driver._switch_lists = Driver._switch_lists
    request = SimpleNamespace(
        activate_controllers=[], start_controllers=[],
        deactivate_controllers=["cartesian_velocity_controller"], stop_controllers=[],
    )
    return Driver._on_switch(driver, request, SimpleNamespace(ok=False))


@pytest.mark.parametrize("jog_direction", [0, 1, -1])
def test_hold_stop_restores_manual_only_after_servo_and_idle_confirmation(monkeypatch, jog_direction):
    driver, tick = hold_fixture(monkeypatch)
    if jog_direction:
        driver._hold_intent_direction = jog_direction
        driver._twist.linear.x = jog_direction * 0.05
        tick()
        assert driver.packets[-1][1][0] == pytest.approx(driver._latest_pose[0] + jog_direction * 0.5)
    driver._last_realtime_state_at = driver_module.time.monotonic() - 0.01
    driver._last_realtime_state = SimpleNamespace(
        robot_state=2, robot_mode=0, program_state=1, EmergencyStop=0, main_code=0,
    )
    calls = []

    def after_feedback(seconds):
        calls.append(("wait", seconds))
        driver._last_realtime_state_at = driver_module.time.monotonic()
        driver._last_realtime_state.robot_state = 1

    monkeypatch.setattr(driver_module.time, "sleep", after_feedback)
    driver._end_servo = lambda _context: calls.append(("servo_end", 0)) or 0
    driver._select_motion_mode = lambda mode: calls.append(("mode", mode))
    driver.get_logger = lambda: SimpleNamespace(info=lambda _message: None)
    driver._restore_manual_after_hold_stop = MethodType(Driver._restore_manual_after_hold_stop, driver)
    assert stop_switch(driver).ok
    assert calls == [("servo_end", 0), ("wait", 0.02), ("mode", 1)]


def test_failed_servo_stop_never_requests_manual_handoff(monkeypatch):
    driver, _ = hold_fixture(monkeypatch)
    driver._end_servo = lambda _context: -4
    driver._disable_after_failed_servo_stop = lambda _context: None
    driver._restore_manual_after_hold_stop = lambda: pytest.fail("unsafe manual handoff")
    assert not stop_switch(driver).ok


def test_deferred_handoff_retries_stop_then_waits_for_new_stationary_feedback(monkeypatch):
    driver, _ = hold_fixture(monkeypatch)
    driver._servo_enabled = False
    driver._servo_cleanup_pending = True
    driver._hardware_emergency_latched = True  # Local fallback, not an explicit emergency stop.
    driver._hardware_fault_latched = True
    driver._hold_intent_direction = 0
    driver._last_realtime_state = SimpleNamespace(
        robot_state=1, program_state=1, actual_qd=(0.0,) * 6, actual_TCP_Speed=(0.0,) * 6,
    )
    calls = []
    driver._reset_command_proxy = lambda: calls.append("fresh connection")
    driver._select_motion_mode = lambda mode: calls.append(mode)
    driver.get_logger = lambda: SimpleNamespace(info=lambda _: None)

    def end_servo(_context, attempts):
        assert attempts == 1
        calls.append("stop")
        if calls.count("stop") == 1:
            return -4
        driver._servo_cleanup_pending = False
        return 0

    driver._end_servo = end_servo
    Driver._schedule_manual_retry(driver)

    def retry(now, feedback_at=None):
        monkeypatch.setattr(driver_module.time, "monotonic", lambda: now)
        driver._last_realtime_state_at = now if feedback_at is None else feedback_at
        Driver._retry_manual_handoff(driver, now)

    driver._last_realtime_state.EmergencyStop = 1
    retry(102.0)
    assert calls == []
    driver._last_realtime_state.EmergencyStop = 0
    retry(102.0)
    assert driver._manual_retry_at == 106.0
    retry(106.0)
    retry(106.01, feedback_at=106.0)
    assert calls == ["fresh connection", "stop", "fresh connection", "stop"]
    retry(106.02)
    assert calls[-1] == 1
    assert driver._manual_retry_at is None
    assert driver._hardware_fault_latched and driver._hardware_emergency_latched


def test_motion_fault_hands_off_after_confirmed_servo_stop(monkeypatch):
    driver, _ = hold_fixture(monkeypatch)
    calls = []

    def motion_fault(*_):
        raise TimeoutError("synthetic ServoCart timeout")

    def confirm_manual(*, allow_latched_fault):
        assert allow_latched_fault
        assert driver._hardware_fault_latched
        assert not driver._servo_enabled
        calls.append("manual")

    driver._robot = SimpleNamespace()
    driver._last_tick = driver_module.time.monotonic()
    driver._send_motion = motion_fault
    driver._publish_health = lambda _: None
    driver._stop_native_drag_best_effort = lambda _: 0
    driver._end_servo = lambda _: calls.append("servo_end") or 0
    driver._restore_manual_after_hold_stop = confirm_manual
    driver.get_logger = lambda: SimpleNamespace(error=lambda _: None)

    Driver._tick(driver)
    driver._send_motion = lambda *_: None
    Driver._tick(driver)
    Driver._tick(driver)

    assert calls == ["servo_end", "manual"]


@pytest.mark.parametrize("cabinet_fault", [0, 14])
def test_latched_fault_handoff_requires_fresh_clean_standstill(monkeypatch, cabinet_fault):
    driver, _ = hold_fixture(monkeypatch)
    driver._hardware_fault_latched = True
    driver._servo_enabled = False
    driver._servo_cleanup_pending = False
    driver._last_realtime_state_at = driver_module.time.monotonic() - 0.01
    driver._last_realtime_state = SimpleNamespace(
        robot_state=1, robot_mode=0, program_state=1, main_code=cabinet_fault,
        actual_qd=(4.0,) * 6,
    )
    calls = []

    def update_feedback(_seconds):
        calls.append("frame")
        driver._last_realtime_state_at = driver_module.time.monotonic()
        if calls.count("frame") == 2:
            driver._last_realtime_state.actual_qd = (0.0,) * 6

    monkeypatch.setattr(driver_module.time, "sleep", update_feedback)
    driver._select_motion_mode = lambda mode: calls.append(mode)
    driver.get_logger = lambda: SimpleNamespace(info=lambda _: None)

    Driver._restore_manual_after_hold_stop(driver, allow_latched_fault=True)

    assert calls == (["frame"] if cabinet_fault else ["frame", "frame", 1])
    assert driver._hardware_fault_latched


def test_successful_slow_rpc_can_continue_only_with_fresh_local_hold_intent(monkeypatch):
    driver, tick = hold_fixture(monkeypatch)
    tick()
    driver._motion_recovery_active = True
    now = driver_module.time.monotonic() + 0.42
    monkeypatch.setattr(driver_module.time, "monotonic", lambda: now)
    monkeypatch.setattr(driver_module.time, "monotonic_ns", lambda: int(now * 1e9))
    old = driver._hold_intent_at
    Driver._on_local_hold_intent(driver, SimpleNamespace(data=1, monotonic_ns=int(old * 1e9)))
    assert driver._hold_intent_at == old
    Driver._on_local_hold_intent(driver, SimpleNamespace(data=1, monotonic_ns=int(now * 1e9)))
    assert driver._hold_intent_at == now
    assert driver._hold_input_armed
    driver._hold_input_armed = False
    Driver._on_local_hold_intent(driver, SimpleNamespace(data=1, monotonic_ns=int(now * 1e9)))
    assert not driver._hold_input_armed


def test_queued_manager_stop_reports_local_failure_without_repeating_stop_rpcs(monkeypatch):
    driver, _ = hold_fixture(monkeypatch)
    calls = []

    def servo_end_timeout():
        calls.append("ServoMoveEnd")
        raise TimeoutError("synthetic timeout")

    def motion_timeout(*_):
        raise TimeoutError("synthetic ServoCart timeout")

    def stop_fallback(name, *_):
        calls.append(name)
        return None, "synthetic timeout"

    driver._robot = SimpleNamespace(ServoMoveEnd=servo_end_timeout)
    driver._reset_command_proxy = lambda: None
    driver._last_tick = driver_module.time.monotonic()
    driver._publish_hold_feedback = lambda _: None
    driver._send_motion = motion_timeout
    driver._publish_health = lambda _: None
    driver._stop_native_drag_best_effort = lambda _: 0
    driver._run_hardware_command = stop_fallback
    driver._end_servo = MethodType(Driver._end_servo, driver)
    driver._disable_after_failed_servo_stop = MethodType(Driver._disable_after_failed_servo_stop, driver)
    driver.get_logger = lambda: SimpleNamespace(error=lambda _: None, warning=lambda _: None)

    Driver._tick(driver)

    assert driver._hardware_fault_latched and driver._hardware_emergency_latched
    assert driver._servo_cleanup_pending and driver._servo_stop_failed
    assert not getattr(driver, "_fault_manual_handoff_pending", False)
    assert not stop_switch(driver).ok
    assert calls == ["ServoMoveEnd", "ServoMoveEnd", "StopMotion", "RobotEnable"]

    driver._robot.ServoMoveEnd = lambda: 0
    assert driver._end_servo("hardware emergency recovery") == 0
    assert not driver._servo_cleanup_pending and not driver._servo_stop_failed
