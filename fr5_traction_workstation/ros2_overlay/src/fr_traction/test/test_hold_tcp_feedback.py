"""Verify the hold-mode feedback path using one in-memory SDK packet."""

import ctypes
import math
import socket
import threading
from types import MethodType, SimpleNamespace

import pytest
from test_absolute_servo_trajectory import Driver, driver_module


class RealtimePacket(ctypes.LittleEndianStructure):
    _pack_ = 1
    _fields_ = [("frame_head", ctypes.c_uint16), ("frame_cnt", ctypes.c_uint8),
                ("data_len", ctypes.c_uint16), ("reading", ctypes.c_uint16),
                ("check_sum", ctypes.c_uint16)]


def realtime_packet(counter, reading):
    payload = bytes(RealtimePacket(0x5A5A, counter, 2, reading, 0))[:-2]
    return payload + (sum(payload) & 0xFFFF).to_bytes(2, "little")


def test_realtime_decoder_uses_verified_frame_under_fragmentation_and_coalescing():
    first = realtime_packet(1, 14)
    corrupt = bytearray(realtime_packet(2, 99))
    corrupt[5] ^= 1
    second = realtime_packet(3, 26)
    buffer = bytearray(b"noise" + first[:1])
    assert list(driver_module._take_realtime_frames(buffer, RealtimePacket)) == []
    assert buffer == first[:1]
    buffer.extend(first[1:] + corrupt + second[:6])
    packets = list(driver_module._take_realtime_frames(buffer, RealtimePacket))
    assert [(p.frame_cnt, p.reading) for p in packets] == [(1, 14)]
    buffer.extend(second[6:] + realtime_packet(4, 39))
    packets = list(driver_module._take_realtime_frames(buffer, RealtimePacket))
    assert [(p.frame_cnt, p.reading) for p in packets] == [(3, 26), (4, 39)]
    assert not buffer


@pytest.mark.parametrize("failure", ["eof", "stalled"])
def test_realtime_receiver_reconnects_on_eof_or_repeated_frame(failure):
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        listener.settimeout(4.0)
        port = listener.getsockname()[1]

        class FakeRPC:
            ROBOT_REALTIME_PORT = port

            def __init__(self, ip):
                self.ip_address = ip
                self.stop_event = threading.Event()
                self.thread = threading.Thread(target=self.robot_state_routine_thread, daemon=True)
                self.thread.start()

        restored = threading.Event()
        module = SimpleNamespace(RPC=FakeRPC, RobotStatePkg=RealtimePacket)
        logger = SimpleNamespace(warning=lambda _: None, info=lambda _: restored.set())
        sdk = driver_module._reconnecting_sdk(module, "127.0.0.1", 0.3, logger)
        try:
            first, _ = listener.accept()
            with first:
                first.settimeout(2)
                first.sendall(realtime_packet(1, 14))
                if failure == "stalled":
                    first.sendall(realtime_packet(1, 99) * 3)
                    assert first.recv(1) == b""
            second, _ = listener.accept()
            with second:
                second.sendall(realtime_packet(2, 27))
                assert restored.wait(2)
                assert sdk.robot_state_pkg.frame_cnt == 2
                assert sdk.robot_state_pkg.reading == 27
        finally:
            sdk.CloseRPC()
            assert not sdk.thread.is_alive()


def feedback_driver():
    state = SimpleNamespace(
        frame_head=0x5A5A,
        frame_cnt=1,
        robot_mode=1,
        jt_cur_pos=[0.0] * 6,
        tl_cur_pos=[600.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        actual_qd=[0.0] * 6,
        ft_sensor_data=[0.0] * 6,
        actual_TCP_Speed=[50.0, -24.0, 2.5, 10.0, -20.0, 30.0],
    )
    return SimpleNamespace(
        _robot=SimpleNamespace(robot_state_pkg=state),
        _last_realtime_state=None,
        _last_realtime_state_at=0.0,
        _feedback_started_at=100.0,
        _realtime_state_timeout_s=0.5,
        _hold_to_move=True,
        _force_reference_custom_active=False,
        _observe_teach_drag_state=lambda _state, _wrench: None,
    )


def test_feedback_loop_publishes_actual_tcp_velocity_in_ros_units():
    driver = feedback_driver()
    done = []
    messages = []
    health = []
    readiness = []
    modes = []
    driver._rate_hz = 100.0
    driver._feedback_stop_event = SimpleNamespace(is_set=lambda: bool(done), wait=done.append)
    driver._hardware_fault_latched = False
    driver._hardware_emergency_latched = False
    driver._hold_feedback_interrupted = False
    driver._hold_next_status_at = 0.0
    driver._command_timeout = 0.25
    driver._hold_feedback_pub = SimpleNamespace(publish=lambda message: readiness.append(message.data))
    driver._robot_mode_pub = SimpleNamespace(publish=lambda message: modes.append(message.data))
    driver._hold_feedback = MethodType(Driver._hold_feedback, driver)
    driver._hold_feedback_ready = MethodType(Driver._hold_feedback_ready, driver)
    driver._publish_hold_feedback = MethodType(Driver._publish_hold_feedback, driver)
    driver._publish_health = health.append
    driver._read_realtime_state = MethodType(Driver._read_realtime_state, driver)
    driver._publish_feedback = MethodType(Driver._publish_feedback, driver)
    driver._joint_pub = driver._wrench_pub = SimpleNamespace(publish=lambda _message: None)
    driver._ee_pub = SimpleNamespace(publish=messages.append)
    stamp = driver_module.PoseTwist().header.stamp
    driver.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: stamp))

    Driver._feedback_loop(driver)
    assert readiness == [True]
    assert modes == [1]

    assert health == [True]
    assert len(messages) == 1
    message = messages[0]
    assert message.header.frame_id == "base_link"
    assert message.pose.position.x == pytest.approx(0.6)
    linear, angular = message.twist.linear, message.twist.angular
    assert [linear.x, linear.y, linear.z] == pytest.approx([0.05, -0.024, 0.0025])
    assert [angular.x, angular.y, angular.z] == pytest.approx(
        [math.radians(value) for value in (10.0, -20.0, 30.0)]
    )


@pytest.mark.parametrize("speed", [[float("nan")] + [0.0] * 5, [0.0] * 5])
def test_invalid_velocity_cannot_reach_stationary_check_as_zero(speed):
    driver = feedback_driver()
    driver._robot.robot_state_pkg.actual_TCP_Speed = speed
    with pytest.raises(RuntimeError, match="TCP velocity feedback is invalid"):
        Driver._read_realtime_state(driver, 100.0)


def test_missing_boot_frame_uses_existing_watchdog_without_reporting_zeroes():
    driver = feedback_driver()
    driver._robot.robot_state_pkg = type("WithoutRealtimePacket", (), {})
    assert Driver._read_realtime_state(driver, 100.2) is None
    assert driver._last_realtime_state_at == 0.0
    with pytest.raises(RuntimeError, match="realtime state stream is stale"):
        Driver._read_realtime_state(driver, 100.6)


def test_fragmented_or_duplicate_sdk_output_does_not_refresh_feedback():
    driver = feedback_driver()
    first = driver._robot.robot_state_pkg
    assert Driver._read_realtime_state(driver, 100.0) is not None
    driver._robot.robot_state_pkg = SimpleNamespace(frame_head=0, frame_cnt=0)
    assert Driver._read_realtime_state(driver, 100.1) is None
    driver._robot.robot_state_pkg = SimpleNamespace(**vars(first))
    assert Driver._read_realtime_state(driver, 100.2) is None
    assert driver._last_realtime_state_at == 100.0
    with pytest.raises(RuntimeError, match="realtime state stream is stale"):
        Driver._read_realtime_state(driver, 100.6)


def test_legacy_feedback_does_not_require_new_velocity_field():
    driver = feedback_driver()
    driver._hold_to_move = False
    del driver._robot.robot_state_pkg.actual_TCP_Speed
    assert Driver._read_realtime_state(driver, 100.0)[-1] is None
