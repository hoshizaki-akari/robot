"""Use the real driver lifecycle methods with a synthetic cabinet/time. No node."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import pytest

spec = importlib.util.spec_from_file_location("test_power_driver", Path(__file__).resolve().parents[1] / "scripts/fr5_direct_driver_node.py")
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
D = m.Fr5DirectDriver


class Fake:
    def __init__(self, enabled=1, **values):
        self.now = 100.0
        self._hold_to_move = True
        self._healthy = True
        self._hold_intent_direction = 0
        self._workstation_power_off_latched = False
        self._shutdown_force_check = (int(self.now*1e9), 0)
        self._pose_wrench_model = NS(estimate=lambda p, q: ([0,0,0], True))
        self._last_native_drag_status = (0,0,0)
        self.state = NS(frame_head=0x5A5A, EmergencyStop=0, main_code=0, sub_code=0,
                        safety_stop0_state=0, safety_stop1_state=0, collisionState=0,
                        ft_sensor_active=1, rbtEnableState=enabled, robot_mode=1,
                        robot_state=1, program_state=1, actual_qd=[0]*6, actual_TCP_Speed=[0]*6,
                        tl_cur_pos=[0]*6, ft_sensor_data=[0]*6)
        vars(self.state).update(values)
        self._recovery_frame = (self.now,self.state)
        self.advance = True
        self.confirm = True
        self.code = 0
        self.calls = []
        self._native_drag_state = lambda: False

    def sleep(self, seconds):
        self.now += seconds
        if self.advance:
            self._recovery_frame = (self.now, NS(**vars(self.state)))
            D._record_shutdown_force(self, self.state.ft_sensor_data[:3], True)

    def _run_hardware_command(self, name, target):
        self.calls.append((name,target))
        if self.confirm and self.code == 0:
            if name == "Mode":
                self.state.robot_mode = target
            else:
                self.state.rbtEnableState = target
        return self.code, "fake"

    def run(self, target, confirmed_at_ns=None):
        if confirmed_at_ns is None:
            confirmed_at_ns = int(self.now*1e9)
        with patch.object(m, "time", NS(monotonic=lambda: self.now,
                                        monotonic_ns=lambda: int(self.now*1e9), sleep=self.sleep)):
            return D._workstation_power_transition(self, NS(), target, confirmed_at_ns)


@pytest.mark.parametrize("initial,target,calls", [(0,1,[("RobotEnable",1)]), (1,1,[]),
                                               (1,0,[("RobotEnable",0)]),(0,0,[])])
def test_power_states(initial, target, calls):
    f=Fake(initial)
    assert f.run(target).success
    assert f.calls == calls
    assert f._workstation_power_off_latched == (target == 0)


@pytest.mark.parametrize("values", [
    {"EmergencyStop":1}, {"main_code":4}, {"safety_stop0_state":1}, {"collisionState":1},
    {"ft_sensor_active":0}, {"robot_state":4}, {"robot_mode":2},
    {"actual_qd":[12,0,0,0,0,0]}, {"actual_TCP_Speed":[15,0,0,0,0,0]},
])
def test_unsafe_close_no_command(values):
    f=Fake(**values)
    assert not f.run(0).success
    assert f.calls == []


def test_stale_feedback_still_refuses_but_pose_coverage_does_not():
    f=Fake()
    f.advance=False
    assert not f.run(0).success
    assert f.calls == []
    f=Fake()
    f._pose_wrench_model=NS(estimate=lambda p,q: ([0,0,0],False))
    assert f.run(0).success
    assert f.calls == [("RobotEnable", 0)]


def test_ack_without_new_state_is_failure_no_repeat():
    f=Fake()
    f.confirm=False
    assert not f.run(0).success
    assert f.calls == [("RobotEnable",0)]
    assert f._workstation_power_off_latched
    assert not f.run(1).success
    assert f.calls == [("RobotEnable",0)]


def test_rpc_failure_retains_inhibit():
    f=Fake()
    f.code=4
    assert not f.run(0).success
    assert f.calls == [("RobotEnable",0)]
    assert f._workstation_power_off_latched


def test_active_servo_or_native_drag_refuses():
    f=Fake()
    f._servo_enabled=True
    assert not f.run(0).success and not f.calls
    f=Fake()
    f._native_drag_state=lambda: True
    assert not f.run(0).success and not f.calls



def test_expired_confirmation_before_or_during_driver_checks_has_no_command():
    for age in (13.0, 11.85):
        f = Fake()
        response = f.run(0, confirmed_at_ns=int((f.now-age)*1e9))
        assert not response.success and not f.calls
        assert "超时" in response.message


def test_force_history_does_not_gate_manual_confirmation():
    f = Fake()
    confirmed_at_ns = int(f.now*1e9)
    with patch.object(m, "time", NS(monotonic_ns=lambda: int(f.now*1e9))):
        f.now += 0.01
        D._record_shutdown_force(f, [0, 0, 8], True)
        f.now += 0.01
        D._record_shutdown_force(f, [0, 0, 0], True)
    response = f.run(0, confirmed_at_ns)
    assert response.success
    assert f.calls == [("RobotEnable", 0)]


def test_sensor_history_does_not_gate_manual_confirmation():
    f = Fake()
    confirmed_at_ns = int(f.now*1e9)
    with patch.object(m, "time", NS(monotonic_ns=lambda: int(f.now*1e9))):
        f.now += 0.30
        D._record_shutdown_force(f, [0, 0, 0], True)
        f._recovery_frame = (f.now, f.state)
    response = f.run(0, confirmed_at_ns)
    assert response.success
    assert f.calls == [("RobotEnable", 0)]


def test_service_without_operator_confirmation_refuses():
    f = Fake()
    response = D._on_workstation_power_off(f, NS(operator_confirmed_unloaded=False), NS())
    assert not response.success and not f.calls



def test_pose_compensation_support_is_not_a_power_gate():
    for enabled in (0, 1):
        f = Fake(enabled)
        f._pose_wrench_model = None
        f._shutdown_force_check = (0, 0)
        response = f.run(0)
        assert response.success
        assert f.calls == ([] if enabled == 0 else [("RobotEnable", 0)])


def test_automatic_mode_and_unsupported_pose_still_disable_directly():
    f = Fake(1, robot_mode=0)
    f._pose_wrench_model = NS(estimate=lambda p, q: ([0, 0, 0], False))
    response = f.run(0)
    assert response.success
    assert f.calls == [("RobotEnable", 0)]


@pytest.mark.parametrize("enabled", [0, 1])
def test_auto_stopped_only_observes_existing_state(enabled):
    f = Fake(enabled, robot_mode=0)
    f._pose_wrench_model = None
    assert f.run(enabled).success
    assert not f.calls
    f = Fake(enabled, robot_mode=0)
    f._pose_wrench_model = None
    result = f.run(1 - enabled)
    assert result.success
    assert f.calls == ([ ("RobotEnable", 1)] if enabled == 0 else [("RobotEnable", 0)])


@pytest.mark.parametrize("values", [
    {"robot_mode": 2}, {"robot_state": 2}, {"program_state": 2},
    {"EmergencyStop": 1}, {"collisionState": 1}, {"ft_sensor_active": 0},
    {"actual_TCP_Speed": [5, 0, 0, 0, 0, 0]},
])
def test_automatic_observation_still_checks_safety(values):
    f = Fake(**{"robot_mode": 0, **values})
    assert not f.run(1).success and not f.calls


def test_mode_change_during_observation_rejects():
    f = Fake(robot_mode=0)
    def changed():
        f.state.robot_mode = 1
        f.sleep(0.01)
        return False
    f._native_drag_state = changed
    assert not f.run(1).success and not f.calls

def test_auto_shutdown_manual_once_then_disable():
    f = Fake(robot_mode=0)
    assert f.run(0).success
    assert f.calls == [("RobotEnable", 0)]


@pytest.mark.parametrize("code", [0, 4, None])
def test_unconfirmed_disable_never_reports_success(code):
    f = Fake(robot_mode=0)
    f.code = code
    f.confirm = False
    assert not f.run(0).success
    assert f.calls == [("RobotEnable", 0)]
    assert f._workstation_power_off_latched


@pytest.mark.parametrize("values", [
    {"EmergencyStop": 1},
    {"program_state": 2}, {"robot_state": 4}, {"actual_qd": [10] * 6},
])
def test_unsafe_auto_never_changes_enable_state(values):
    f = Fake(robot_mode=0, **values)
    assert not f.run(0).success and not f.calls


def test_manual_confirmation_expiry_still_prevents_disable():
    f = Fake(robot_mode=0)
    assert not f.run(0, int((f.now - 13.0) * 1e9)).success
    assert f.calls == []


def pending_enable():
    f = Fake(0)
    f.confirm = False
    result = f.run(1)
    assert not result.success and result.message == "POWER_ENABLE_PENDING"
    return f


def status(f):
    with patch.object(m.time, "monotonic", lambda: f.now):
        return D._on_workstation_power_status(f, None, NS())


def test_enable_delayed_feedback_observes_without_resending():
    f = pending_enable()
    for _ in range(300):
        f.sleep(0.2)
        assert status(f).message == "POWER_ENABLE_PENDING"
    assert not f.run(1).success
    f.state.rbtEnableState = 1
    f.sleep(0.02)
    assert status(f).success
    assert f.calls == [("RobotEnable", 1)]


def test_pending_enable_stale_feedback_blocks():
    f = pending_enable()
    f.now += 1
    assert "过期" in status(f).message
    assert f._workstation_power_off_latched


def test_shutdown_supersedes_pending_enable():
    f = pending_enable()
    f.confirm = True
    assert f.run(0).success
    assert not status(f).success
    assert f.calls == [("RobotEnable", 1), ("RobotEnable", 0)]
