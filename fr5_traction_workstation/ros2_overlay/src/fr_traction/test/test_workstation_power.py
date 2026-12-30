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
            self.state.rbtEnableState = target
        return self.code, "fake"

    def run(self, target, confirmed_at_ns=None, require_already_disabled=False):
        if confirmed_at_ns is None:
            confirmed_at_ns = int(self.now*1e9)
        with patch.object(m, "time", NS(monotonic=lambda: self.now,
                                        monotonic_ns=lambda: int(self.now*1e9), sleep=self.sleep)):
            return D._workstation_power_transition(self, NS(), target, confirmed_at_ns,
                                                       require_already_disabled)


@pytest.mark.parametrize("initial,target,calls", [(0,1,[("RobotEnable",1)]), (1,1,[]),
                                               (1,0,[("RobotEnable",0)]),(0,0,[])])
def test_power_states(initial, target, calls):
    f=Fake(initial)
    assert f.run(target).success
    assert f.calls == calls
    assert f._workstation_power_off_latched == (target == 0)


@pytest.mark.parametrize("values", [
    {"EmergencyStop":1}, {"main_code":4}, {"safety_stop0_state":1}, {"collisionState":1},
    {"ft_sensor_active":0}, {"robot_state":4}, {"robot_mode":0},
    {"actual_qd":[12,0,0,0,0,0]}, {"actual_TCP_Speed":[15,0,0,0,0,0]},
    {"ft_sensor_data":[10,0,0,0,0,0]}, {"ft_sensor_data":[float("nan"),0,0,0,0,0]},
])
def test_unsafe_close_no_command(values):
    f=Fake(**values)
    assert not f.run(0).success
    assert f.calls == []


def test_stale_or_unsupported_no_command():
    f=Fake()
    f.advance=False
    assert not f.run(0).success
    assert f.calls == []
    f=Fake()
    f._pose_wrench_model=NS(estimate=lambda p,q: ([0,0,0],False))
    assert not f.run(0).success
    assert f.calls == []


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


def test_force_violation_after_confirmation_is_sticky_even_when_slack_returns():
    f = Fake()
    confirmed_at_ns = int(f.now*1e9)
    with patch.object(m, "time", NS(monotonic_ns=lambda: int(f.now*1e9))):
        f.now += 0.01
        D._record_shutdown_force(f, [0, 0, 8], True)
        f.now += 0.01
        D._record_shutdown_force(f, [0, 0, 0], True)
    response = f.run(0, confirmed_at_ns)
    assert not response.success and not f.calls
    assert "未持续" in response.message


def test_sensor_gap_after_confirmation_is_sticky():
    f = Fake()
    confirmed_at_ns = int(f.now*1e9)
    with patch.object(m, "time", NS(monotonic_ns=lambda: int(f.now*1e9))):
        f.now += 0.30
        D._record_shutdown_force(f, [0, 0, 0], True)
        f._recovery_frame = (f.now, f.state)
    response = f.run(0, confirmed_at_ns)
    assert not response.success and not f.calls


def test_service_without_operator_confirmation_refuses():
    f = Fake()
    response = D._on_workstation_power_off(f, NS(operator_confirmed_unloaded=False), NS())
    assert not response.success and not f.calls



def test_disabled_only_without_force_support_never_sends_enable_rpc():
    for enabled in (0, 1):
        f = Fake(enabled)
        f._pose_wrench_model = None
        f._shutdown_force_check = (0, 0)
        response = f.run(0, require_already_disabled=True)
        assert response.success == (enabled == 0)
        assert not f.calls


def test_disabled_only_checks_no_state_change_before_exit():
    f = Fake(0)
    def drag_query():
        f.state.rbtEnableState = 1
        f.sleep(0.01)
        return False
    f._native_drag_state = drag_query
    assert not f.run(0, require_already_disabled=True).success
    assert not f.calls
