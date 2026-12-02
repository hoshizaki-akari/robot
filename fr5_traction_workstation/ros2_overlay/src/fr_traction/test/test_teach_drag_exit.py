"""Read only SDK state snapshots; never construct a robot or ROS node."""
from types import SimpleNamespace

import pytest

from test_native_drag_driver import Fr5DirectDriver, OldSdk, fake_driver, module


def setup():
    driver = fake_driver(OldSdk(), [0.0] * 6)
    driver._teach_drag_seen = False
    driver._teach_drag_ignore_until_clear = False
    driver.events = []
    driver._teach_drag_exit_pub = SimpleNamespace(publish=driver.events.append)
    driver.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        to_msg=lambda: module.WrenchStamped().header.stamp))
    driver._robot.robot_state_pkg.robot_state = 1
    return driver


def observe(driver, state, wrench=None):
    driver._robot.robot_state_pkg.robot_state = state
    Fr5DirectDriver._observe_teach_drag_state(driver, driver._robot.robot_state_pkg,
                                             wrench or [20.0, -3.0, 4.0, 0.0, 0.0, 0.0])


def test_exit_event_requires_prior_drag_and_is_emitted_once_with_current_force():
    driver = setup()
    observe(driver, 1)
    assert not driver.events
    observe(driver, 4)
    observe(driver, 4)
    observe(driver, 1)
    observe(driver, 1)
    assert len(driver.events) == 1
    assert driver.events[0].wrench.force.x == 20.0
    assert driver.events[0].header.frame_id == "base_link"


def test_manual_teach_interrupts_a_still_enabled_servo_and_blocks_old_commands():
    driver = setup()
    driver._servo_enabled = True
    driver._twist = module.Twist()
    driver._twist.linear.x = 0.02
    observe(driver, 4)
    assert driver._physical_teach_reported
    assert driver._teach_drag_motion_blocked
    assert driver._twist.linear.x == 0.0
    Fr5DirectDriver._send_motion(driver, 10.0, 0.01)
    assert not driver._robot.calls
    observe(driver, 1)
    assert len(driver.events) == 1
    assert not driver._physical_teach_reported
    assert driver._teach_drag_motion_blocked  # Only a new explicit activation clears it.


def test_automatic_servo_state_four_and_trailing_packets_are_not_physical_teach():
    driver = setup()
    driver._servo_enabled = True
    driver._robot.robot_state_pkg.robot_mode = 0
    observe(driver, 4)
    driver._servo_enabled = False
    observe(driver, 4)
    observe(driver, 1)
    assert not driver.events
    driver._robot.robot_state_pkg.robot_mode = 1
    observe(driver, 4)
    observe(driver, 1)
    assert len(driver.events) == 1


@pytest.mark.parametrize("physical", [False, True])
def test_manual_state_four_directly_after_servo_is_checked_for_physical_teach(physical):
    driver = setup()
    driver._servo_enabled = True
    driver._robot.robot_state_pkg.robot_mode = 0
    observe(driver, 4)
    driver._servo_enabled = False
    driver._robot.robot_state_pkg.robot_mode = 1
    driver._last_realtime_state_at = 100.0
    driver._query_physical_teach = lambda: physical
    observe(driver, 4)
    assert not driver._physical_teach_reported
    Fr5DirectDriver._poll_ambiguous_physical_teach(driver, 100.0)
    assert driver._physical_teach_reported is physical
    observe(driver, 1)
    observe(driver, 1)
    assert len(driver.events) == int(physical)


def test_exit_can_report_running_while_settling_and_invalid_force_waits_for_a_new_packet():
    driver = setup()
    observe(driver, 4)
    observe(driver, 2, [float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0])
    assert not driver.events
    observe(driver, 2, [11.0, 2.0, 3.0, 0.0, 0.0, 0.0])
    observe(driver, 1)
    assert len(driver.events) == 1
    assert driver.events[0].wrench.force.x == 11.0
    assert not driver._physical_teach_reported


def test_repeated_physical_teach_cycles_emit_one_exit_each():
    driver = setup()
    for cycle in range(3):
        observe(driver, 4)
        observe(driver, 1)
        observe(driver, 1)
        assert len(driver.events) == cycle + 1


def test_native_drag_requires_a_confirmed_physical_switch_before_emitting_teach_events():
    driver = setup()
    driver._native_drag_active = True
    driver._last_realtime_state_at = 100.0
    driver._query_physical_teach = lambda: False
    observe(driver, 4)
    Fr5DirectDriver._poll_ambiguous_physical_teach(driver, 100.0)
    assert not driver.events
    assert not driver._physical_teach_reported
    driver._query_physical_teach = lambda: True
    Fr5DirectDriver._poll_ambiguous_physical_teach(driver, 100.2)
    assert driver._physical_teach_reported
    # Even before native OFF is acknowledged, the confirmed switch overrides
    # the local native ownership flag. Exiting is observed exactly once.
    observe(driver, 4)
    observe(driver, 1)
    assert len(driver.events) == 1
    assert not driver._physical_teach_reported


def test_native_teach_probe_is_rate_limited_and_failure_never_invents_a_teach_exit():
    driver = setup()
    driver._native_drag_active = True
    driver._last_realtime_state_at = 100.0
    observe(driver, 4)
    calls = []

    def unavailable():
        calls.append(True)
        raise TimeoutError("bounded read timeout")

    driver._query_physical_teach = unavailable
    Fr5DirectDriver._poll_ambiguous_physical_teach(driver, 100.0)
    Fr5DirectDriver._poll_ambiguous_physical_teach(driver, 100.05)
    assert len(calls) == 1
    assert not driver._hardware_fault_latched
    assert not driver._physical_teach_reported
    observe(driver, 1)
    assert not driver.events


def test_physical_switch_query_uses_only_readonly_rpc_with_bounded_transport(monkeypatch):
    driver = setup()
    driver._robot_ip = "192.0.2.1"
    calls = []

    class Observer:
        def __enter__(self):
            return self

        def __exit__(self, *_args):
            pass

        def IsInDragTeach(self):
            calls.append("IsInDragTeach")
            return [0, 1]

    def proxy(url, *, transport):
        assert url == "http://192.0.2.1:20003"
        assert isinstance(transport, module._TimeoutTransport)
        return Observer()

    monkeypatch.setattr(module.xmlrpc.client, "ServerProxy", proxy)
    assert Fr5DirectDriver._query_physical_teach(driver)
    assert calls == ["IsInDragTeach"]
    assert not driver._robot.calls


def test_native_drag_and_its_trailing_packets_do_not_trigger_recalibration():
    driver = setup()
    driver._native_drag_active = True
    observe(driver, 4)
    driver._native_drag_active = False
    observe(driver, 4)
    observe(driver, 1)
    assert not driver.events
    observe(driver, 4)
    observe(driver, 1)
    assert len(driver.events) == 1


def test_fault_and_plain_mode_changes_do_not_trigger_recalibration():
    driver = setup()
    driver._robot.robot_state_pkg.robot_mode = 0
    observe(driver, 1)
    driver._robot.robot_state_pkg.robot_mode = 1
    observe(driver, 1)
    assert not driver.events
    observe(driver, 4)
    driver._robot.robot_state_pkg.EmergencyStop = 1
    observe(driver, 1)
    driver._robot.robot_state_pkg.EmergencyStop = 0
    observe(driver, 1)
    assert not driver.events


def test_software_drag_rejects_external_physical_drag_without_motion_commands():
    driver = setup()
    driver._robot.robot_state_pkg.robot_state = 4
    response = SimpleNamespace(success=True, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert not response.success
    assert response.message.startswith("PHYSICAL_TEACH_ACTIVE:")
    assert not driver._robot.calls
    assert not driver._robot.references


def test_force_gate_cycles_keep_reference_until_final_operator_stop():
    driver = setup()
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    assert len(driver._robot.references) == 1
    Fr5DirectDriver._on_native_drag_gate_stop(driver, None, response)
    assert response.success
    assert not driver._native_drag_active
    assert driver._force_reference_custom_active
    assert len(driver._robot.references) == 1
    Fr5DirectDriver._on_native_drag_start(driver, None, response)
    assert response.success
    assert len(driver._robot.references) == 1
    Fr5DirectDriver._on_native_drag_stop(driver, None, response)
    assert response.success
    assert not driver._force_reference_custom_active
    assert len(driver._robot.references) == 2


def test_passive_automatic_recovery_check_never_resets_enables_or_moves():
    driver = setup()
    response = SimpleNamespace(success=False, message="")
    Fr5DirectDriver._on_auto_recovery_check(driver, None, response)
    assert response.success
    assert not driver._robot.calls
    assert not driver._robot.references
    assert driver._robot.servo_start_calls == 0
    driver._robot.robot_state_pkg.EmergencyStop = 1
    Fr5DirectDriver._on_auto_recovery_check(driver, None, response)
    assert not response.success
    driver._robot.robot_state_pkg.EmergencyStop = 0
    driver._hardware_fault_latched = True
    Fr5DirectDriver._on_auto_recovery_check(driver, None, response)
    assert not response.success
    driver._hardware_fault_latched = False
    driver._servo_cleanup_pending = True
    Fr5DirectDriver._on_auto_recovery_check(driver, None, response)
    assert not response.success
