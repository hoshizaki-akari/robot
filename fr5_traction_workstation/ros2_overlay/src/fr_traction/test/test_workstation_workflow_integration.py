"""
Run the real manager/controller against fake feedback, never a robot driver.

Source ROS, the fairino_msgs install and the newly built fr_traction install,
then run with FR5_TEST_INSTALL_PREFIX=/tmp/fr5-workflow-install pytest -q <file>.
The explicit install prefix opts in. Every participant uses localhost-only
ROS domain 89 by default, or 91 when FR5_TEST_ROS_DOMAIN_ID=91. No SDK is imported.
"""

import csv
import math
import os
import signal
import subprocess
import threading
import time
from collections import deque
from itertools import pairwise
from pathlib import Path

import pytest
import rclpy
from controller_manager_msgs.srv import SwitchController
from fairino_msgs.msg import PoseTwist
from fr_traction.msg import PoseCompensatedWrench, TimedHoldIntent, TractionCommand, TractionStatus
from fr_traction.srv import SetOperationMode, SetTargetForce
from geometry_msgs.msg import Twist, Vector3, WrenchStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Int8
from std_srvs.srv import Trigger

# Imports do not initialize DDS. Force isolation before any context or child.
TEST_ROS_DOMAIN = "91" if os.environ.get("FR5_TEST_ROS_DOMAIN_ID") == "91" else "89"
os.environ["ROS_DOMAIN_ID"] = TEST_ROS_DOMAIN
os.environ["ROS_LOCALHOST_ONLY"] = "1"

pytestmark = pytest.mark.skipif(
    not os.environ.get("FR5_TEST_INSTALL_PREFIX"),
    reason="Set FR5_TEST_INSTALL_PREFIX to explicitly enable isolated ROS integration.",
)


def vector(message):
    return (message.x, message.y, message.z)


def close_direction(actual, expected, tolerance=0.02):
    return math.dist(actual, expected) < tolerance


class WorkflowHarness:
    """Publish only synthetic feedback and serve fake hardware handoffs."""

    def __init__(self, directory, hold_to_move=False, hold_stop_timeout=10.0, pose_compensation=False,
                 timed_hold=False, hold_thresholds=(1.0, 3.0)):
        assert os.environ["ROS_DOMAIN_ID"] == TEST_ROS_DOMAIN
        assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
        prefix = Path(os.environ["FR5_TEST_INSTALL_PREFIX"]).resolve()
        candidates = (prefix / "fr_traction/lib/fr_traction", prefix / "lib/fr_traction")
        self.binary_dir = next(
            (path for path in candidates if (path / "traction_manager_node").is_file()), None
        )
        assert self.binary_dir is not None, f"No manager binary in {prefix}"
        assert hasattr(TractionCommand, "DIRECTION_SEARCH"), "Source the new message install first"
        self.directory = directory
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("fake_workstation_feedback", context=self.context)
        self.executor = MultiThreadedExecutor(num_threads=3, context=self.context)
        self.executor.add_node(self.node)
        self.processes = []
        self.logs = []
        self.status = None
        self.statuses = deque(maxlen=3000)
        self.status_times = deque(maxlen=3000)
        self.commands = deque(maxlen=3000)
        self.twists = deque(maxlen=3000)
        self.calibration_events = 0
        self.switch_calls = []
        self.native_calls = []
        self.native_stop_delay_s = 0.0
        self.switch_stop_ok = True
        self.switch_start_delay_s = 0.0
        self.switch_stop_delay_s = 0.0
        self.joint_speed = 0.0
        self.linear_speed = 0.0
        self.native_stop_entered = threading.Event()
        self.wrench_paused = False
        self.hardware_healthy = True
        self.allow_fault = False
        self.offset = (12.0, -3.0, 6.0)
        self.force = (0.0, 0.0, 0.0)
        self.position = (0.4, 0.2, 0.3)
        self.orientation = (0.0, 0.0, 0.0, 1.0)
        self.hold_intent = 0
        self.timed_hold = timed_hold
        self.hold_stop_reason = ""
        self.hold_resume_direction = (0.0, 0.0, 0.0)
        self.hold_feedback_ready = True
        self.hold_intent_pub = None
        if hold_to_move:
            self.hold_intent_pub = self.node.create_publisher(
                TimedHoldIntent if timed_hold else Int8,
                "/traction/local_hold_intent" if timed_hold else "/traction/hold_intent", 1,
            )
            self.hold_feedback_pub = self.node.create_publisher(
                Bool, "/controller_manager/hold_feedback_ready", 1
            )
        self.pose_compensation = pose_compensation
        self.pose_supported = True
        wrench_type = PoseCompensatedWrench if pose_compensation else WrenchStamped
        self.wrench_pub = self.node.create_publisher(wrench_type, "/test/raw_wrench", 10)
        self.teach_exit_pub = self.node.create_publisher(
            WrenchStamped, "/controller_manager/teach_drag_exit_wrench", 10,
        )
        self.pose_pub = self.node.create_publisher(PoseTwist, "/test/ee_state", 10)
        self.joint_pub = self.node.create_publisher(JointState, "/test/joint_states", 10)
        health_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.health_pub = self.node.create_publisher(Bool, "/test/hardware_healthy", health_qos)
        self.command_link_recovered_pub = self.node.create_publisher(
            Empty, "/controller_manager/command_link_recovered", 10
        )
        self.physical_teach_pub = self.node.create_publisher(
            Bool, "/controller_manager/physical_teach_drag_active", health_qos)
        self.node.create_subscription(TractionStatus, "/traction/status", self.on_status, 10)
        self.node.create_subscription(
            TractionCommand, "/traction/command",
            lambda message: self.commands.append((time.monotonic(), message)), 10,
        )
        self.node.create_subscription(
            Twist, "/test/command_cart_vel",
            lambda message: self.twists.append((time.monotonic(), message)), 10,
        )
        self.node.create_subscription(
            Bool, "/traction/slack_calibration", self.on_calibration, health_qos,
        )
        self.switch_group = MutuallyExclusiveCallbackGroup()
        self.switch_service = self.create_switch_service()
        self.node.create_service(
            Trigger, "/test/native_drag_start",
            lambda request, response: self.on_native("start", request, response),
        )
        self.node.create_service(
            Trigger, "/test/native_drag_stop",
            lambda request, response: self.on_native("stop", request, response),
            callback_group=ReentrantCallbackGroup(),
        )
        self.node.create_service(
            Trigger, "/test/native_drag_gate_stop",
            lambda request, response: self.on_native("stop", request, response),
        )
        self.node.create_timer(0.01, self.publish_feedback)
        self.clients = {
            name: self.node.create_client(Trigger, f"/traction/{name}")
            for name in (
                "start", "stop", "unload", "prepare", "reset_transient_fault", "emergency_stop",
                "reset_fault",
            )
        }
        self.mode_client = self.node.create_client(
            SetOperationMode, "/traction/set_operation_mode"
        )
        self.target_client = self.node.create_client(SetTargetForce, "/traction/set_target_force")
        self.parameters_client = self.node.create_client(
            SetParametersAtomically, "/traction_manager/set_parameters_atomically"
        )
        manager_parameters = {
            "hold_to_move": "true" if hold_to_move else "false",
            "local_timed_hold_intent": "true" if timed_hold else "false",
            "pose_compensation_enabled": "true" if pose_compensation else "false",
            "hold_stop_response_timeout_s": hold_stop_timeout,
            "wrench_topic": "/test/raw_wrench",
            "ee_state_topic": "/test/ee_state",
            "joint_state_topic": "/test/joint_states",
            "hardware_health_topic": "/test/hardware_healthy",
            "controller_manager_switch_service": "/test/switch_controller",
            "native_drag_start_service": "/test/native_drag_start",
            "native_drag_stop_service": "/test/native_drag_stop",
            "native_drag_gate_stop_service": "/test/native_drag_gate_stop",
            "data_directory": str(directory / "sessions"),
            "require_ui_heartbeat": "false",
            # Match formal hardware-launch budgets rather than the class's
            # legacy 100 ms wrench timeout under WSL scheduler jitter.
            "wrench_timeout_s": 1.2,
            "ee_state_timeout_s": 1.2,
            "controller_health_timeout_s": 1.2,
            "motion_pause_timeout_s": 0.25,
        }
        controller_parameters = {
            "wrench_topic": "/traction/corrected_wrench",
            "ee_state_topic": "/test/ee_state",
            "cartesian_command_topic": "/test/command_cart_vel",
            "wrench_timeout_s": 0.25,
            "command_timeout_s": 0.25,
        }
        if hold_to_move and hold_thresholds is not None:
            manager_parameters["hold_slack_force_n"], manager_parameters["hold_direction_lock_force_n"] = hold_thresholds
        self.launch("traction_controller_node", controller_parameters)
        self.launch("traction_manager_node", manager_parameters)

    def launch(self, executable, parameters):
        command = [str(self.binary_dir / executable), "--ros-args"]
        for name, value in parameters.items():
            command.extend(["-p", f"{name}:={value}"])
        log = (self.directory / f"{executable}.log").open("w+", encoding="utf-8")
        self.logs.append(log)
        environment = dict(os.environ, ROS_DOMAIN_ID=TEST_ROS_DOMAIN, ROS_LOCALHOST_ONLY="1")
        self.processes.append(subprocess.Popen(
            command, env=environment, stdout=log, stderr=subprocess.STDOUT,
        ))

    def on_status(self, message):
        self.status = message
        self.statuses.append(message)
        self.status_times.append((time.monotonic(), message))

    def on_calibration(self, message):
        self.calibration_events += int(message.data)

    def create_switch_service(self):
        return self.node.create_service(
            SwitchController, "/test/switch_controller", self.on_switch,
            callback_group=self.switch_group,
        )

    def on_switch(self, request, response):
        delay = self.switch_stop_delay_s if request.stop_controllers else self.switch_start_delay_s
        self.switch_calls.append(request)
        if delay > 0.0:
            time.sleep(delay)
        response.ok = self.switch_stop_ok if request.stop_controllers else True
        return response

    def on_native(self, action, _request, response):
        self.native_calls.append(action)
        if action == "stop" and self.native_stop_delay_s > 0.0:
            self.native_stop_entered.set()
            time.sleep(self.native_stop_delay_s)
        response.success = True
        response.message = "Fake controller handoff accepted"
        return response

    def publish_feedback(self):
        stamp = self.node.get_clock().now().to_msg()
        wrench = WrenchStamped()
        wrench.header.stamp = stamp
        wrench.header.frame_id = "base_link"
        wrench.wrench.force.x, wrench.wrench.force.y, wrench.wrench.force.z = (
            offset + force for offset, force in zip(self.offset, self.force)
        )
        if not self.wrench_paused:
            self.wrench_pub.publish(PoseCompensatedWrench(wrench=wrench, supported=self.pose_supported)
                                    if self.pose_compensation else wrench)
        pose = PoseTwist()
        pose.header.stamp = stamp
        pose.header.frame_id = "base_link"
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = self.position
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = self.orientation
        pose.twist.linear.x = self.linear_speed
        self.pose_pub.publish(pose)
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = [f"j{index}" for index in range(1, 7)]
        joints.position = [0.0] * 6
        joints.velocity = [self.joint_speed] * 6
        self.joint_pub.publish(joints)
        self.health_pub.publish(Bool(data=self.hardware_healthy))
        if self.hold_intent_pub is not None:
            if self.hold_intent is not None:
                if self.timed_hold:
                    self.hold_intent_pub.publish(TimedHoldIntent(
                        data=self.hold_intent, monotonic_ns=time.monotonic_ns(),
                        stop_reason=self.hold_stop_reason,
                        resume_direction_base=Vector3(
                            x=self.hold_resume_direction[0],
                            y=self.hold_resume_direction[1],
                            z=self.hold_resume_direction[2],
                        ),
                    ))
                else:
                    self.hold_intent_pub.publish(Int8(data=self.hold_intent))
            self.hold_feedback_pub.publish(Bool(data=self.hold_feedback_ready))

    def diagnostics(self):
        status = self.status
        detail = "No status" if status is None else (
            f"state={status.state} calibrated={status.calibrated} "
            f"force={status.actual_force_n} fault={status.fault_code} "
            f"reason={status.stop_reason} message={status.message}"
        )
        for log in self.logs:
            log.flush()
            detail += f"\n{Path(log.name).name}:\n{Path(log.name).read_text()[-3000:]}"
        return detail

    def pump(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            assert all(process.poll() is None for process in self.processes), self.diagnostics()
            self.executor.spin_once(timeout_sec=0.005)
            assert self.allow_fault or self.status is None or self.status.state not in (
                TractionStatus.FAULT, TractionStatus.EMERGENCY_STOP
            ), self.diagnostics()

    def wait(self, predicate, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return
            self.pump(0.01)
        raise AssertionError(self.diagnostics())

    def call(self, name):
        client = self.clients[name]
        response = self.request(client, Trigger.Request())
        assert response.success, response.message + "\n" + self.diagnostics()
        return response

    def request(self, client, request):
        self.wait(client.service_is_ready)
        future = client.call_async(request)
        self.wait(future.done)
        return future.result()

    def mode(self, mode):
        request = SetOperationMode.Request()
        request.mode = mode
        response = self.request(self.mode_client, request)
        assert response.success, response.message
        self.wait(lambda: self.status is not None and self.status.operation_mode == mode)

    def ready(self):
        self.wait(lambda: self.status is not None and self.status.calibrated)
        self.wait(lambda: self.status.state == TractionStatus.READY)
        self.pump(0.1)

    def close(self):
        for process in self.processes:
            if process.poll() is None:
                process.terminate()
        for process in self.processes:
            try:
                process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3.0)
        self.executor.remove_node(self.node)
        self.node.destroy_node()
        self.executor.shutdown()
        self.context.shutdown()
        for log in self.logs:
            log.close()


@pytest.fixture
def workstation(tmp_path):
    harness = WorkflowHarness(tmp_path)
    try:
        harness.ready()
        yield harness
    finally:
        harness.close()


@pytest.fixture
def held_workstation(tmp_path):
    harness = WorkflowHarness(tmp_path, hold_to_move=True)
    try:
        harness.ready()
        harness.wait(lambda: harness.status.ready)
        yield harness
    finally:
        harness.close()


def test_release_while_starting_cannot_activate_on_delayed_reply(held_workstation):
    robot = held_workstation
    robot.switch_start_delay_s = 0.35
    robot.force = (8.0, 0.0, 0.0)
    robot.pump(0.25)
    robot.hold_intent = 1
    robot.wait(lambda: any(request.start_controllers for request in robot.switch_calls))
    robot.hold_intent = 0
    robot.wait(lambda: robot.status.message == "正在确认伺服停止")
    robot.hold_intent = -1
    robot.pump(0.6)
    assert robot.status.ready
    assert len(robot.switch_calls) == 2
    assert all(command.mode == TractionCommand.DISABLED for _, command in robot.commands)
    robot.hold_intent = 0
    robot.pump(0.05)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.hold_direction == 1)
    robot.wait(lambda: robot.commands[-1][1].mode == TractionCommand.HOLD_JOG)


def test_missing_stop_confirmation_faults_and_operator_can_reconfirm(tmp_path):
    robot = WorkflowHarness(tmp_path, hold_to_move=True, hold_stop_timeout=0.55)
    try:
        robot.ready()
        robot.wait(lambda: robot.status.ready)
        robot.force = (8.0, 0.0, 0.0)
        robot.pump(0.25)
        robot.hold_intent = 1
        robot.wait(lambda: robot.commands[-1][1].mode == TractionCommand.HOLD_JOG)
        robot.switch_stop_delay_s = 0.85
        robot.allow_fault = True
        robot.hold_intent = 0
        robot.wait(lambda: robot.status.message == "正在确认伺服停止")
        assert not (tmp_path / "sessions" / "sessions_multimode.csv").exists()
        robot.hold_intent = -1
        robot.wait(lambda: robot.status.fault_code == "CARTESIAN_STOP_RESPONSE_TIMEOUT")
        robot.pump(0.4)
        assert not robot.status.ready
        assert robot.status.hold_direction == 0
        assert robot.commands[-1][1].mode == TractionCommand.DISABLED
        assert len(robot.switch_calls) == 2
        with (tmp_path / "sessions" / "sessions_multimode.csv").open() as records:
            [summary] = list(csv.DictReader(records))
        assert summary["final_state"] == str(TractionStatus.FAULT)
        assert "伺服停止" in summary["stop_reason"]

        robot.switch_stop_delay_s = 0.0
        robot.switch_stop_ok = False
        response = robot.request(robot.clients["reset_fault"], Trigger.Request())
        assert not response.success
        robot.wait(lambda: len(robot.switch_calls) == 3)
        robot.pump(0.10)
        response = robot.request(robot.clients["reset_fault"], Trigger.Request())
        assert not response.success
        assert robot.status.state == TractionStatus.FAULT
        assert len(robot.switch_calls) == 3

        robot.pump(0.5)
        robot.switch_stop_ok = True
        response = robot.request(robot.clients["reset_fault"], Trigger.Request())
        assert not response.success
        robot.wait(lambda: len(robot.switch_calls) == 4)
        robot.pump(0.05)
        robot.call("reset_fault")
        robot.wait(lambda: robot.status.ready)
        assert robot.status.calibrated
        assert robot.status.hold_direction == 0
    finally:
        robot.close()


@pytest.mark.parametrize("accepted", [True, False])
def test_hold_record_waits_for_controller_stop_result(held_workstation, accepted):
    robot = held_workstation
    robot.force = (8.0, 0.0, 0.0)
    robot.pump(0.25)
    robot.hold_intent = 1
    robot.wait(lambda: robot.commands and robot.commands[-1][1].mode == TractionCommand.HOLD_JOG)
    robot.switch_stop_delay_s = 0.3
    robot.switch_stop_ok = accepted
    robot.allow_fault = not accepted
    robot.hold_intent = 0
    robot.wait(lambda: robot.status.message == "正在确认伺服停止")
    index = robot.directory / "sessions" / "sessions_multimode.csv"
    assert not index.exists()
    if accepted:
        robot.wait(lambda: robot.status.ready)
    else:
        robot.wait(lambda: robot.status.fault_code == "CARTESIAN_STOP_FAILED")
    with index.open() as records:
        [summary] = list(csv.DictReader(records))
    final_state = TractionStatus.COMPLETED if accepted else TractionStatus.FAULT
    assert summary["final_state"] == str(final_state)
    assert (summary["stop_reason"] == "HOLD_RELEASED") == accepted


def test_hold_command_link_recovery_confirms_stop_and_requires_new_press(held_workstation):
    robot = held_workstation
    robot.force = (8.0, 0.0, 0.0)
    robot.pump(0.25)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.allow_fault = True
    robot.switch_stop_ok = False
    robot.hardware_healthy = False
    robot.wait(lambda: robot.status.fault_code == "ROS2_CONTROL_ERROR")
    robot.wait(lambda: len(robot.switch_calls) == 2)
    robot.hardware_healthy = True
    robot.pump(0.2)
    assert robot.status.state == TractionStatus.FAULT
    assert not robot.status.ready
    robot.switch_stop_ok = True
    robot.command_link_recovered_pub.publish(Empty())
    robot.wait(lambda: robot.status.ready)
    assert len(robot.switch_calls) == 3
    assert robot.switch_calls[-1].stop_controllers
    robot.pump(0.25)
    assert robot.commands[-1][1].mode == TractionCommand.DISABLED
    assert robot.status.calibrated and robot.calibration_events == 1
    robot.hold_intent = 0
    robot.pump(0.05)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)


def test_switch_service_wait_requires_a_fresh_press_when_available(held_workstation):
    robot = held_workstation
    robot.node.destroy_service(robot.switch_service)
    robot.wait(lambda: robot.status.message == "等待伺服控制服务")
    assert not robot.status.ready
    robot.hold_intent = 1
    robot.pump(0.1)
    robot.switch_service = robot.create_switch_service()
    robot.wait(lambda: robot.status.ready)
    robot.pump(0.1)
    assert robot.status.hold_direction == 0
    assert not robot.switch_calls
    robot.hold_intent = 0
    robot.pump(0.05)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.hold_direction == 1)


def test_hold_calibration_waits_for_tcp_standstill(tmp_path):
    robot = WorkflowHarness(tmp_path, hold_to_move=True)
    try:
        robot.linear_speed = 0.01
        robot.wait(lambda: robot.status is not None and robot.status.state == TractionStatus.READY)
        robot.pump(0.65)
        assert not robot.status.calibrated
        response = robot.request(robot.clients["prepare"], Trigger.Request())
        assert not response.success

        robot.linear_speed = 0.0
        robot.wait(lambda: robot.status.ready)
        assert robot.status.calibrated
        first_count = robot.calibration_events
        robot.linear_speed = 0.01
        robot.pump(0.05)
        response = robot.request(robot.clients["prepare"], Trigger.Request())
        assert not response.success
        assert robot.calibration_events == first_count
        robot.linear_speed = 0.0
        robot.wait(lambda: robot.status.ready)
        robot.call("prepare")
        robot.wait(lambda: robot.calibration_events == first_count + 1)
    finally:
        robot.close()


def test_hold_storage_failure_keeps_stop_and_next_press_available(held_workstation):
    robot = held_workstation
    directory = robot.directory / "sessions"
    moved = directory.with_name("offline-sessions")
    directory.rename(moved)
    directory.touch()

    robot.force = (8.0, 0.0, 0.0)
    robot.pump(0.25)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.stop_reason == "HOLD_RECORD_UNAVAILABLE")
    assert robot.status.state == TractionStatus.READY
    assert not robot.switch_calls
    directory.unlink()
    moved.rename(directory)
    robot.pump(0.10)
    assert not robot.switch_calls

    robot.hold_intent = 0
    robot.pump(0.05)
    robot.hold_intent = 1
    robot.wait(lambda: robot.commands[-1][1].mode == TractionCommand.HOLD_JOG)
    directory.rename(moved)
    directory.touch()
    robot.hold_intent = 0
    robot.wait(lambda: robot.status.stop_reason == "HOLD_RELEASED" and robot.status.ready)
    assert robot.commands[-1][1].mode == TractionCommand.DISABLED
    assert len(robot.switch_calls) == 2

    directory.unlink()
    moved.rename(directory)
    robot.hold_intent = -1
    robot.wait(lambda: robot.commands[-1][1].mode == TractionCommand.HOLD_JOG)
    assert robot.status.calibrated


def test_hold_startup_reverse_moves_opposite_tool_search(held_workstation):
    robot = held_workstation
    assert close_direction(vector(robot.status.decrease_direction_base), (0.0, 0.0, 1.0))
    # Tool Z+ points along base X+ after this rotation.
    robot.orientation = (0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5))
    robot.wait(lambda: close_direction(vector(robot.status.decrease_direction_base), (1.0, 0.0, 0.0)))
    assert robot.status.hold_reverse_available
    assert vector(robot.status.hold_recorded_direction_base) == (0.0, 0.0, 0.0)
    robot.hold_intent = -1
    robot.wait(lambda: robot.status.hold_direction == -1 and
               robot.commands[-1][1].mode == TractionCommand.HOLD_JOG)
    assert robot.commands[-1][1].physical_jog_direction
    assert close_direction(vector(robot.commands[-1][1].locked_direction_base), (1.0, 0.0, 0.0))
    robot.wait(lambda: robot.twists and robot.twists[-1][1].linear.x > 0.01)
    robot.hold_intent = 0
    robot.wait(lambda: robot.status.ready and robot.status.stop_reason == "HOLD_RELEASED")
    robot.wait(lambda: robot.twists[-1][1].linear.x == 0.0)
    assert vector(robot.status.hold_recorded_direction_base) == (0.0, 0.0, 0.0)
    robot.hold_intent = 1
    robot.wait(lambda: robot.commands[-1][1].mode == TractionCommand.DIRECTION_SEARCH)
    assert close_direction(vector(robot.commands[-1][1].locked_direction_base), (-1.0, 0.0, 0.0))
    robot.hold_intent = 0
    robot.wait(lambda: robot.status.ready)


def test_hold_jog_stops_on_input_loss_and_reacquires_after_slack(held_workstation):
    robot = held_workstation
    assert robot.status.hold_to_move
    assert robot.status.hold_reverse_available
    assert not robot.request(robot.clients["start"], Trigger.Request()).success
    robot.force = (10.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 9.0)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.hold_direction == 1)
    robot.wait(lambda: robot.twists and robot.twists[-1][1].linear.x > 0.048)
    assert not robot.commands[-1][1].physical_jog_direction
    assert robot.status.hold_reverse_available
    assert close_direction(vector(robot.status.decrease_direction_base), (-1.0, 0.0, 0.0))
    robot.hold_intent = None
    robot.wait(lambda: robot.status.stop_reason == "HOLD_INTENT_LOST" and robot.status.ready)
    robot.wait(lambda: robot.twists and robot.twists[-1][1].linear.x == 0.0)
    robot.hold_intent = 1
    robot.pump(0.25)
    assert robot.status.hold_direction == 0

    robot.hold_intent = 0
    robot.force = (0.0, 0.0, 0.0)
    robot.wait(lambda: not robot.status.direction_locked)
    assert robot.status.hold_reverse_available
    robot.hold_intent = -1
    robot.wait(lambda: robot.status.state == TractionStatus.RELEASING)
    robot.wait(lambda: robot.twists and robot.twists[-1][1].linear.x < -0.048)
    assert robot.status.actual_force_n < 1.0
    robot.hold_intent = 0
    robot.wait(lambda: robot.status.stop_reason == "HOLD_RELEASED" and robot.status.ready)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.state == TractionStatus.PRETENSION)
    robot.wait(lambda: (
        robot.commands and robot.commands[-1][1].mode == TractionCommand.DIRECTION_SEARCH
    ))
    robot.hold_intent = 0
    robot.wait(lambda: robot.status.stop_reason == "HOLD_RELEASED" and robot.status.ready)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.state == TractionStatus.PRETENSION)
    robot.force = (0.0, 8.0, 0.0)
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.wait(lambda: robot.twists and robot.twists[-1][1].linear.y > 0.01)
    assert robot.status.hold_direction == 1
    assert close_direction(vector(robot.status.locked_direction_base), (0, 1, 0))
    assert robot.calibration_events == 1


def test_hold_requires_only_live_feedback_and_requires_new_press_after_loss(held_workstation):
    robot = held_workstation
    robot.force = (10.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 9.0)
    robot.hold_intent = 1
    robot.wait(lambda: robot.twists and robot.twists[-1][1].linear.x > 0.048)
    robot.hold_feedback_ready = False
    robot.wait(lambda: robot.status.stop_reason == "HOLD_FEEDBACK_LOST")
    assert robot.status.hold_direction == 0
    assert not robot.status.ready
    robot.wait(lambda: robot.twists[-1][1].linear.x == 0.0)
    robot.hold_feedback_ready = True
    robot.wait(lambda: robot.status.ready)
    robot.pump(0.25)
    assert robot.status.hold_direction == 0
    robot.hold_intent = 0
    robot.pump(0.08)
    robot.hold_intent = -1
    robot.wait(lambda: robot.twists[-1][1].linear.x < -0.048)


def test_hold_control_stall_recovers_after_stop_and_accepts_new_reverse_press(held_workstation):
    robot = held_workstation
    robot.force = (10.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 9.0)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.hold_direction == 1)
    robot.hold_intent = 0
    robot.force = (0.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.ready and robot.status.actual_force_n < 1.0)
    robot.hold_intent = -1
    robot.wait(lambda: robot.twists and robot.twists[-1][1].linear.x < -0.048)

    manager = robot.processes[-1]
    manager.send_signal(signal.SIGSTOP)
    try:
        robot.pump(0.40)
    finally:
        manager.send_signal(signal.SIGCONT)
    robot.wait(lambda: robot.status.ready and robot.status.stop_reason == "HOLD_CONTROL_STALL")
    robot.pump(0.15)
    assert robot.status.hold_direction == 0
    assert robot.status.hold_reverse_available
    robot.hold_intent = 0
    robot.pump(0.08)
    robot.hold_intent = -1
    robot.wait(lambda: robot.twists[-1][1].linear.x < -0.048)


def test_pose_compensation_preserves_load_and_allows_off_sample_search(tmp_path):
    robot = WorkflowHarness(tmp_path, hold_to_move=True, pose_compensation=True)
    try:
        robot.offset = (0.0, 0.0, 0.0)
        robot.force = (6.0, 0.0, 0.0)
        robot.ready()
        robot.wait(lambda: robot.status.ready and robot.status.actual_force_n > 5.5)
        assert robot.status.pose_compensation_enabled and robot.status.pose_compensation_supported
        robot.force = (0.0, 0.0, 0.0)
        robot.pose_supported = False
        robot.wait(lambda: robot.status.ready and robot.status.actual_force_n < 1.0)
        assert not robot.status.pose_compensation_supported
        robot.hold_intent = 1
        robot.wait(lambda: robot.commands[-1][1].mode == TractionCommand.DIRECTION_SEARCH)
        robot.pose_supported = True
        robot.wait(lambda: robot.status.pose_compensation_supported)
        robot.pose_supported = False
        robot.wait(lambda: not robot.status.pose_compensation_supported)
        assert robot.status.hold_direction == 1
        robot.force = (6.0, 0.0, 0.0)
        robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
        assert robot.status.direction_locked
    finally:
        robot.close()


def test_hold_thresholds_reacquire_direction_after_slack_and_lock_at_eight(tmp_path):
    robot = WorkflowHarness(tmp_path, hold_to_move=True, pose_compensation=True, hold_thresholds=None)

    def set_thresholds(slack, lock):
        request = SetParametersAtomically.Request()
        request.parameters = [Parameter(
            name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
        ) for name, value in (("hold_slack_force_n", slack), ("hold_direction_lock_force_n", lock))]
        return robot.request(robot.parameters_client, request).result.successful

    try:
        robot.offset = (0.0, 0.0, 0.0)
        robot.force = (6.0, 0.0, 0.0)
        robot.pose_supported = False
        robot.ready()
        robot.wait(lambda: robot.status.ready and robot.status.actual_force_n > 5.5)
        assert robot.status.hold_slack_force_n == 5.0
        assert robot.status.hold_direction_lock_force_n == 8.0
        assert not robot.status.hold_rope_slack
        robot.hold_intent = 1
        robot.wait(lambda: robot.commands[-1][1].mode == TractionCommand.DIRECTION_SEARCH)
        assert not set_thresholds(6.0, 9.0)
        assert not robot.status.direction_locked
        robot.force = (8.0, 0.0, 0.0)
        robot.wait(lambda: robot.status.state == TractionStatus.TRACTION and robot.status.direction_locked)
        robot.hold_intent = 0
        robot.wait(lambda: robot.status.ready and robot.status.hold_direction == 0)
        robot.force = (4.9, 0.0, 0.0)
        robot.wait(lambda: robot.status.hold_rope_slack and not robot.status.direction_locked)
        assert robot.status.hold_reverse_available
        robot.hold_intent = 1
        robot.wait(lambda: robot.commands[-1][1].mode == TractionCommand.DIRECTION_SEARCH)
        robot.hold_intent = 0
        robot.wait(lambda: robot.status.ready and robot.status.hold_direction == 0)
        assert not set_thresholds(9.0, 8.0)
        assert set_thresholds(6.0, 9.0)
        robot.wait(lambda: robot.status.hold_slack_force_n == 6.0 and robot.status.hold_direction_lock_force_n == 9.0)
    finally:
        robot.close()


def test_local_timed_hold_records_input_stop_cause(tmp_path):
    robot = WorkflowHarness(tmp_path, hold_to_move=True, timed_hold=True)
    try:
        robot.ready()
        robot.force = (6.0, 0.0, 0.0)
        robot.wait(lambda: robot.status.ready and robot.status.actual_force_n > 5.5)
        robot.hold_intent = 1
        robot.wait(lambda: robot.status.hold_direction == 1 and robot.status.state == TractionStatus.TRACTION)
        robot.hold_stop_reason = "HOLD_PEDAL_DISCONNECTED"
        robot.hold_intent = 0
        robot.wait(lambda: robot.status.ready and robot.status.stop_reason == "HOLD_PEDAL_DISCONNECTED")
    finally:
        robot.close()


def test_hold_empty_search_can_restart_only_after_release_and_new_press(held_workstation):
    robot = held_workstation
    initial_completion = robot.status.hold_completion_count
    robot.hold_intent = 1
    robot.wait(lambda: robot.commands and robot.commands[-1][1].mode == TractionCommand.DIRECTION_SEARCH)
    robot.position = (0.4, 0.2, -0.01)
    robot.wait(lambda: robot.status.stop_reason == "DIRECTION_SEARCH_NO_FORCE" and robot.status.ready)
    robot.pump(0.25)
    assert robot.status.hold_direction == 0
    assert robot.status.hold_reverse_available
    assert robot.status.hold_completion_count == initial_completion + 1

    robot.hold_intent = 0
    robot.pump(0.10)
    robot.hold_intent = 1
    robot.wait(lambda: robot.commands[-1][1].mode == TractionCommand.DIRECTION_SEARCH)
    assert robot.status.calibrated


def test_hold_feedback_loss_logs_the_manager_channel_ages(held_workstation):
    robot = held_workstation
    robot.force = (10.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 9.0)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.wrench_paused = True
    robot.wait(lambda: robot.status.stop_reason == "HOLD_FEEDBACK_LOST")
    diagnostics = robot.diagnostics()
    assert "HOLD_FEEDBACK_LOST source=manager" in diagnostics
    assert "wrench_valid=1 age=" in diagnostics
    assert "motion_feedback_timeout=0.250 s" in diagnostics
    assert robot.status.hold_direction == 0


@pytest.mark.parametrize("direction", [1, -1])
def test_timed_hold_feedback_retry_requires_retained_axis(tmp_path, direction):
    robot = WorkflowHarness(tmp_path, hold_to_move=True, timed_hold=True)
    try:
        robot.ready()
        robot.force = (6.0, 0.0, 0.0)
        robot.wait(lambda: robot.status.ready and robot.status.actual_force_n > 5.5)
        robot.hold_intent = 1
        robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
        axis = vector(robot.status.hold_recorded_direction_base)
        assert close_direction(axis, (1.0, 0.0, 0.0))
        if direction < 0:
            robot.hold_intent = 0
            robot.wait(lambda: robot.status.ready)
            robot.hold_intent = direction
            robot.wait(lambda: robot.status.state == TractionStatus.RELEASING)

        robot.wrench_paused = True
        robot.wait(lambda: robot.status.stop_reason == "HOLD_FEEDBACK_LOST")
        robot.hold_intent = 0
        robot.wrench_paused = False
        if direction < 0:
            # A retreat may resume even when the slack condition invalidates
            # the forward lock. It still needs the same retained reverse axis.
            robot.force = (0.0, 0.0, 0.0)
            robot.wait(lambda: robot.status.hold_rope_slack)
        robot.wait(lambda: robot.status.ready)
        assert vector(robot.status.hold_recorded_direction_base) == axis

        robot.hold_resume_direction = (0.0, 1.0, 0.0)
        robot.hold_intent = direction
        robot.pump(0.15)
        assert robot.status.ready and robot.status.hold_direction == 0
        assert "Hold feedback retry rejected" in robot.diagnostics()

        robot.hold_intent = 0
        robot.pump(0.10)
        start = time.monotonic()
        robot.hold_resume_direction = axis
        robot.hold_intent = direction
        robot.wait(lambda: robot.twists and robot.twists[-1][0] > start
                   and direction * robot.twists[-1][1].linear.x > 0.04)
        assert not any(
            command.mode == TractionCommand.DIRECTION_SEARCH
            for stamp, command in robot.commands if stamp > start
        )

        robot.hold_intent = 0
        robot.wait(lambda: robot.status.ready and robot.status.stop_reason == "HOLD_RELEASED")
        robot.hold_intent = direction
        robot.pump(0.15)
        assert robot.status.ready and robot.status.hold_direction == 0
    finally:
        robot.close()


def test_hold_speed_setting_drives_both_directions_and_cannot_change_mid_motion(held_workstation):
    robot = held_workstation

    def set_speed(value):
        request = SetParametersAtomically.Request()
        request.parameters = [Parameter(
            name="hold_speed_mm_s",
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value),
        )]
        return robot.request(robot.parameters_client, request).result.successful

    assert not set_speed(51.0)
    assert set_speed(17.5)
    robot.wait(lambda: robot.status.hold_speed_mm_s == 17.5)
    robot.force = (10.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 9.0)
    for direction in (1, -1):
        robot.hold_intent = direction
        robot.wait(lambda: robot.status.hold_direction == direction and robot.twists and
                   abs(robot.twists[-1][1].linear.x - direction * 0.0175) < 0.0003)
        assert not set_speed(25.0)
        robot.hold_intent = 0
        robot.wait(lambda: robot.status.ready and robot.status.hold_speed_mm_s == 17.5)


def test_hold_teach_preserves_zero_and_relocks_existing_load_without_search(held_workstation):
    robot = held_workstation
    robot.force = (10.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 9.0)
    robot.hold_intent = 1
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.physical_teach_pub.publish(Bool(data=True))
    robot.wait(lambda: robot.status.stop_reason == "PHYSICAL_TEACH_INTERRUPTED")
    assert not robot.status.hold_reverse_available
    robot.force = (0.0, 8.0, 0.0)
    robot.linear_speed = 0.02
    robot.physical_teach_pub.publish(Bool(data=False))
    robot.pump(0.3)
    assert not robot.status.ready
    robot.linear_speed = 0.0
    robot.wait(lambda: robot.status.ready and robot.status.direction_available)
    assert not robot.status.direction_locked
    assert robot.status.actual_force_n > 7.5
    assert robot.calibration_events == 1
    robot.pump(0.2)
    assert robot.status.hold_direction == 0
    robot.hold_intent = 0
    robot.pump(0.08)
    restart_at = time.monotonic()
    robot.hold_intent = 1
    robot.wait(lambda: robot.twists and robot.twists[-1][1].linear.y > 0.01)
    assert not any(
        command.mode == TractionCommand.DIRECTION_SEARCH
        for stamp, command in list(robot.commands) if stamp > restart_at
    )


@pytest.mark.parametrize("first_pedal", [-1, 1])
def test_hold_teach_refreshes_taut_direction_until_either_pedal_locks_it(tmp_path, first_pedal):
    robot = WorkflowHarness(tmp_path, hold_to_move=True, pose_compensation=True, hold_thresholds=None)
    try:
        robot.offset = (0.0, 0.0, 0.0)
        robot.force = (12.0, 0.0, 0.0)
        robot.ready()
        robot.hold_intent = 1
        robot.wait(lambda: robot.twists[-1][1].linear.x > 0.04)
        robot.physical_teach_pub.publish(Bool(data=True))
        robot.wait(lambda: robot.status.stop_reason == "PHYSICAL_TEACH_INTERRUPTED")
        robot.hold_intent = 0

        robot.pose_supported = False
        robot.force = (0.0, 4.0, 0.0)
        robot.linear_speed = 0.02
        robot.physical_teach_pub.publish(Bool(data=False))
        robot.pump(0.30)
        assert not robot.status.ready and not robot.status.hold_reverse_available
        robot.linear_speed = 0.0
        robot.wait(lambda: robot.status.ready and not robot.status.hold_reverse_available)

        # The rope becomes taut only after the initial exit window. The
        # refreshed direction must be usable without a tool-axis search.
        robot.force = (0.0, 6.0, 0.0)
        robot.wait(lambda: robot.status.ready and robot.status.direction_available)
        assert not robot.status.direction_locked
        assert robot.status.hold_reverse_available
        assert close_direction(vector(robot.status.locked_direction_base), (0.0, 1.0, 0.0))

        # Tension still points elsewhere by the time the first pedal is used.
        robot.force = (0.0, 0.0, 6.0)
        robot.wait(lambda: robot.status.ready and robot.status.direction_available and
                   close_direction(vector(robot.status.locked_direction_base), (0.0, 0.0, 1.0)))
        assert not robot.status.direction_locked
        assert robot.status.hold_direction == 0
        restart_at = time.monotonic()
        for pedal in (first_pedal, -first_pedal):
            robot.hold_intent = pedal
            # With the harness's identity tool orientation, the controller's
            # existing tool-Z sign correction inverts the manager's Z command.
            robot.wait(lambda: robot.status.direction_locked and
                       -pedal * robot.twists[-1][1].linear.z > 0.04)
            command = robot.commands[-1][1]
            assert command.mode == TractionCommand.HOLD_JOG
            assert close_direction(vector(command.locked_direction_base), (0.0, 0.0, float(pedal)))
            assert abs(robot.twists[-1][1].linear.x) < 0.001
            assert abs(robot.twists[-1][1].linear.y) < 0.001
            assert close_direction(vector(robot.status.hold_recorded_direction_base), (0.0, 0.0, 1.0))
            robot.hold_intent = 0
            robot.wait(lambda: robot.status.ready and robot.status.hold_direction == 0)
            robot.force = (0.0, 6.0, 0.0)
            robot.wait(lambda: robot.status.fy > 5.0)
        assert all(command.mode != TractionCommand.DIRECTION_SEARCH
                   for stamp, command in robot.commands if stamp > restart_at)
        assert robot.calibration_events == 1
    finally:
        robot.close()


def test_automatic_calibration_direction_updates_lock_and_manual_recalibration(workstation):
    robot = workstation
    assert robot.calibration_events == 1
    assert robot.status.actual_force_n < 0.01
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (8.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.direction_available, timeout=3.0)
    assert close_direction(vector(robot.status.locked_direction_base), (1.0, 0.0, 0.0))
    robot.force = (0.0, 8.0, 0.0)
    robot.pump(0.2)
    assert close_direction(vector(robot.status.locked_direction_base), (1.0, 0.0, 0.0))
    robot.wait(
        lambda: close_direction(vector(robot.status.locked_direction_base), (0.0, 1.0, 0.0)),
        timeout=4.5,
    )
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    locked = vector(robot.status.locked_direction_base)
    robot.force = (200.0, 0.0, 0.0)
    robot.pump(2.3)
    assert robot.status.direction_locked
    assert close_direction(vector(robot.status.locked_direction_base), locked)
    assert robot.status.actual_force_n > 190.0
    robot.call("stop")
    robot.ready()
    robot.mode(SetOperationMode.Request.ASSISTED_DRAG)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.DRAGGING)
    robot.call("stop")
    robot.ready()
    assert robot.calibration_events == 1
    assert robot.status.actual_force_n > 190.0
    robot.force = (0.0, 0.0, 0.0)
    robot.pump(0.2)
    robot.call("prepare")
    robot.wait(lambda: robot.calibration_events == 2)
    robot.wait(lambda: not robot.status.direction_available and not robot.status.direction_locked)
    assert not robot.status.direction_available
    assert not robot.status.direction_locked


def test_unload_can_interrupt_target_motion_and_stops_at_one_newton(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (20.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 19.0)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.call("unload")
    robot.wait(lambda: robot.status.state == TractionStatus.RELEASING)
    robot.wait(lambda: any(
        command.mode == TractionCommand.UNLOADING for _, command in list(robot.commands)
    ))
    robot.wait(lambda: bool(robot.twists) and robot.twists[-1][1].linear.x < -0.005)
    assert abs(robot.twists[-1][1].linear.y) < 1e-6
    assert robot.status.direction_locked
    robot.force = (4.5, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n < 5.0)
    robot.pump(0.3)
    assert robot.status.state == TractionStatus.RELEASING
    assert robot.twists[-1][1].linear.x < 0.0
    robot.force = (1.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.state == TractionStatus.READY)
    assert robot.status.stop_reason == "UNLOAD_AT_OR_BELOW_1N"
    assert robot.status.calibrated and robot.calibration_events == 1
    robot.pump(0.1)
    assert math.hypot(*vector(robot.twists[-1][1].linear)) < 1e-9


def test_unload_at_one_newton_also_ends_active_target_traction(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (20.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 19.0)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.force = (0.8, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n <= 1.0)
    robot.call("unload")
    robot.wait(lambda: robot.status.state == TractionStatus.READY)
    assert robot.status.stop_reason == "UNLOAD_AT_OR_BELOW_1N"
    finished_at = time.monotonic()
    robot.pump(0.25)
    assert not any(
        stamp > finished_at and command.mode == TractionCommand.POSITIONING
        for stamp, command in list(robot.commands)
    )
    assert math.hypot(*vector(robot.twists[-1][1].linear)) < 1e-9


def test_unload_can_start_between_one_and_five_newtons(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (20.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 19.0)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.force = (4.5, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n < 5.0)
    robot.call("unload")
    robot.wait(lambda: robot.status.state == TractionStatus.RELEASING)
    robot.wait(lambda: bool(robot.twists) and robot.twists[-1][1].linear.x < 0.0)
    robot.force = (0.8, 0.0, 0.0)
    robot.wait(lambda: robot.status.state == TractionStatus.READY)
    assert robot.status.stop_reason == "UNLOAD_AT_OR_BELOW_1N"


def test_stop_cancels_delayed_native_drag_to_unload_handoff(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (20.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.direction_available, timeout=3.0)
    robot.mode(SetOperationMode.Request.ASSISTED_DRAG)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.DRAGGING)
    robot.wait(lambda: robot.native_calls == ["start"])
    robot.native_stop_delay_s = 0.7
    robot.call("unload")
    robot.wait(robot.native_stop_entered.is_set)
    robot.call("stop")
    cancelled_at = time.monotonic()
    robot.wait(lambda: robot.status.state == TractionStatus.READY)
    assert robot.status.stop_reason == "UNLOAD_CANCELLED"
    robot.pump(0.3)
    assert not any(
        stamp > cancelled_at and command.mode == TractionCommand.UNLOADING
        for stamp, command in list(robot.commands)
    )
    assert not robot.switch_calls
    assert robot.native_calls == ["start", "stop"]


def test_target_limit_can_be_raised_and_removed_constant_force_mode_is_rejected(workstation):
    robot = workstation
    response = robot.request(robot.mode_client, SetOperationMode.Request(mode=0))
    assert not response.success
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    assert robot.status.target_force_max_n == 100.0
    response = robot.request(robot.target_client, SetTargetForce.Request(target_force_n=101.0))
    assert not response.success
    request = SetParametersAtomically.Request()
    request.parameters = [Parameter(
        name="target_force_max_n",
        value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=200.0),
    )]
    response = robot.request(robot.parameters_client, request)
    assert response.result.successful, response.result.reason
    robot.wait(lambda: robot.status.target_force_max_n == 200.0)
    response = robot.request(robot.target_client, SetTargetForce.Request(target_force_n=180.0))
    assert response.success, response.message
    robot.force = (20.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 19.0)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    assert robot.status.target_force_n == 180.0
    robot.force = (200.0, 0.0, 0.0)
    robot.pump(0.4)
    assert robot.status.actual_force_n > 190.0
    assert not robot.status.fault_code


@pytest.mark.parametrize("settled_force_n", [7.1, 12.9])
def test_target_arrival_requires_one_second_inside_force_window(workstation, settled_force_n):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (6.8, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 6.7)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.pump(1.4)
    assert robot.status.state == TractionStatus.TRACTION
    robot.force = (settled_force_n, 0.0, 0.0)
    robot.wait(lambda: abs(robot.status.actual_force_n - settled_force_n) < 0.05)
    robot.pump(0.6)
    assert robot.status.state == TractionStatus.TRACTION
    robot.wait(lambda: robot.status.state == TractionStatus.POSITION_HOLD, timeout=1.5)
    entered_at = next(t for t, status in robot.status_times
                      if status.state == TractionStatus.TRACTION
                      and abs(status.actual_force_n - 10.0) <= 3.0)
    reached_at = next(t for t, status in robot.status_times
                      if status.state == TractionStatus.POSITION_HOLD)
    assert 0.85 <= reached_at - entered_at <= 1.3
    assert robot.status.position_reached
    assert robot.status.direction_locked
    assert abs(robot.status.actual_force_n - 10.0) <= 3.0
    robot.call("stop")
    robot.ready()
    assert not robot.status.direction_locked
    assert robot.calibration_events == 1


def test_target_arrival_restarts_confirmation_after_leaving_band(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (8.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 7.9)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.pump(0.6)
    robot.force = (6.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n < 6.5)
    robot.force = (8.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 7.9)
    robot.pump(0.6)
    assert robot.status.state == TractionStatus.TRACTION
    robot.wait(lambda: robot.status.state == TractionStatus.POSITION_HOLD, timeout=1.5)
    assert robot.status.position_reached


def test_target_change_restarts_one_second_arrival_confirmation(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (10.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 9.9)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.pump(0.6)
    response = robot.request(robot.target_client, SetTargetForce.Request(target_force_n=11.0))
    assert response.success, response.message
    robot.pump(0.6)
    assert robot.status.state == TractionStatus.TRACTION
    robot.wait(lambda: robot.status.state == TractionStatus.POSITION_HOLD, timeout=1.0)
    assert robot.status.position_reached


def test_zero_target_is_valid_but_cannot_start_a_new_direction_search(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    for value in (-5.0, float("nan"), float("inf"), 101.0):
        response = robot.request(robot.target_client, SetTargetForce.Request(target_force_n=value))
        assert not response.success
    response = robot.request(robot.target_client, SetTargetForce.Request(target_force_n=0.0))
    assert response.success, response.message
    robot.wait(lambda: robot.status.target_force_n == 0.0)
    response = robot.request(robot.clients["start"], Trigger.Request())
    assert not response.success
    robot.pump(0.2)
    assert robot.status.state == TractionStatus.READY
    assert not robot.status.direction_locked
    assert all(command.mode != TractionCommand.DIRECTION_SEARCH for _, command in robot.commands)
    assert not robot.switch_calls


def test_live_zero_target_and_adjustment_after_hold_keep_session_direction(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (10.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 9.9)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.POSITION_HOLD, timeout=3.0)
    locked = vector(robot.status.locked_direction_base)
    robot.pump(0.2)  # Fake controller stop confirmation must finish before resuming.
    response = robot.request(robot.target_client, SetTargetForce.Request(target_force_n=5.0))
    assert response.success, response.message
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    assert not robot.status.position_reached
    response = robot.request(robot.target_client, SetTargetForce.Request(target_force_n=0.0))
    assert response.success, response.message
    robot.wait(lambda: robot.status.target_force_n == 0.0)
    robot.wait(lambda: any(
        command.mode == TractionCommand.POSITIONING and command.target_force_n == 0.0
        for _, command in robot.commands
    ))
    robot.wait(lambda: bool(robot.twists) and robot.twists[-1][1].linear.x < 0.0)
    robot.force = (2.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n < 2.1)
    robot.pump(0.6)
    assert robot.status.state == TractionStatus.TRACTION
    robot.wait(lambda: robot.status.state == TractionStatus.POSITION_HOLD, timeout=1.5)
    assert robot.status.position_reached
    assert robot.status.direction_locked
    assert close_direction(vector(robot.status.locked_direction_base), locked)
    assert robot.calibration_events == 1
    robot.force = (8.0, 0.0, 0.0)
    robot.pump(0.4)
    assert robot.status.state == TractionStatus.POSITION_HOLD  # No force chasing.


def test_automatic_tool_z_search_stops_at_three_newtons_and_locks_target_direction(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    assert not robot.status.direction_available
    # A rotated tool catches an accidental use of base Z instead of Tool Z.
    robot.orientation = (0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5))
    robot.pump(0.1)
    robot.call("start")
    robot.wait(lambda: bool(robot.commands) and (
        robot.commands[-1][1].mode == TractionCommand.DIRECTION_SEARCH
    ))
    command = robot.commands[-1][1]
    assert close_direction(vector(command.locked_direction_base), (-1.0, 0.0, 0.0))
    robot.wait(lambda: bool(robot.twists) and robot.twists[-1][1].linear.x < -0.005)
    robot.force = (0.0, 2.9, 0.0)
    robot.pump(0.15)
    assert robot.status.state == TractionStatus.PRETENSION
    robot.force = (0.0, 3.1, 0.0)
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    assert robot.status.direction_locked
    assert close_direction(vector(robot.status.locked_direction_base), (0.0, 1.0, 0.0))
    robot.force = (8.0, 0.0, 0.0)
    robot.pump(0.3)
    assert close_direction(vector(robot.status.locked_direction_base), (0.0, 1.0, 0.0))


@pytest.mark.parametrize("stop_by_travel", [False, True])
def test_empty_direction_search_has_one_attempt_and_never_faults(workstation, stop_by_travel):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.PRETENSION)
    robot.wait(lambda: any(
        command.mode == TractionCommand.DIRECTION_SEARCH
        for _, command in list(robot.commands)
    ))
    if stop_by_travel:
        robot.position = (0.4, 0.2, -0.001)
    robot.wait(lambda: robot.status.state == TractionStatus.READY, timeout=6.0)
    assert robot.status.stop_reason == "DIRECTION_SEARCH_NO_FORCE"
    assert not robot.status.direction_available
    assert robot.status.calibrated
    if not stop_by_travel:
        commands = list(robot.commands)
        distance = sum(
            (next_stamp - stamp) * command.linear_speed_mps
            for (stamp, command), (next_stamp, _) in pairwise(commands)
            if command.mode == TractionCommand.DIRECTION_SEARCH
        )
        assert abs(distance - 0.30) < 0.01
        assert max(command.linear_speed_mps for _, command in commands) <= 0.113
    finished_at = time.monotonic()
    robot.pump(2.2)
    assert not any(
        timestamp > finished_at and command.mode == TractionCommand.DIRECTION_SEARCH
        for timestamp, command in list(robot.commands)
    )
    assert robot.status.state == TractionStatus.READY
    assert robot.calibration_events == 1


def test_transient_search_contact_resumes_without_restarting_five_second_budget(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.call("start")
    robot.wait(lambda: any(
        command.mode == TractionCommand.DIRECTION_SEARCH
        for _, command in list(robot.commands)
    ))
    started_at = next(
        stamp for stamp, command in list(robot.commands)
        if command.mode == TractionCommand.DIRECTION_SEARCH
    )
    robot.pump(0.45)
    robot.force = (3.2, 0.0, 0.0)
    robot.pump(0.07)
    robot.force = (0.8, 0.0, 0.0)
    spike_ended_at = time.monotonic()
    robot.wait(lambda: any(
        stamp > spike_ended_at + 0.20 and command.mode == TractionCommand.DIRECTION_SEARCH
        for stamp, command in list(robot.commands)
    ), timeout=2.0)
    assert not robot.status.direction_locked
    robot.wait(lambda: robot.status.state == TractionStatus.READY, timeout=5.5)
    assert robot.status.stop_reason == "DIRECTION_SEARCH_NO_FORCE"
    assert 4.8 < time.monotonic() - started_at < 5.6
    assert len(robot.switch_calls) == 2  # One activation and one final stop.


def test_native_drag_stays_enabled_across_five_newtons_until_operator_stop(workstation):
    robot = workstation
    robot.call("start")
    robot.wait(lambda: robot.native_calls == ["start"])
    robot.wait(lambda: robot.status.state == TractionStatus.DRAGGING)
    for force in ((2.0, 3.0, 0.0), (5.0, 0.0, 0.0), (3.6, 4.8, 0.0), (0.0, 0.0, 0.0)):
        robot.force = force
        robot.pump(0.2)
        assert robot.native_calls == ["start"]
        assert not robot.status.fault_code
    robot.call("stop")
    robot.ready()
    assert robot.native_calls == ["start", "stop"]
    assert robot.calibration_events == 1


def test_physical_teach_exit_recalibrates_loaded_force_once(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (9.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.direction_available)
    event = WrenchStamped()
    event.header.frame_id = "base_link"
    event.header.stamp = robot.node.get_clock().now().to_msg()
    event.wrench.force.x, event.wrench.force.y, event.wrench.force.z = (
        offset + force for offset, force in zip(robot.offset, robot.force)
    )
    robot.teach_exit_pub.publish(event)
    robot.wait(lambda: robot.calibration_events == 2 and robot.status.actual_force_n < 0.05)
    assert not robot.status.direction_available
    robot.teach_exit_pub.publish(event)
    robot.pump(0.2)
    assert robot.calibration_events == 2
    assert robot.status.state == TractionStatus.READY


def test_teach_exit_event_stops_active_traction_then_recalibrates_without_bool_topic(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (6.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 5.9)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    event = WrenchStamped()
    event.header.frame_id = "base_link"
    event.header.stamp = robot.node.get_clock().now().to_msg()
    event.wrench.force.x, event.wrench.force.y, event.wrench.force.z = (
        offset + force for offset, force in zip(robot.offset, robot.force)
    )
    robot.teach_exit_pub.publish(event)
    robot.wait(lambda: robot.calibration_events == 2 and robot.status.actual_force_n < 0.05)
    assert robot.status.state == TractionStatus.READY
    assert robot.status.stop_reason == "PHYSICAL_TEACH_INTERRUPTED"
    assert not robot.status.direction_locked
    robot.pump(0.3)
    assert robot.status.state == TractionStatus.READY
    assert robot.calibration_events == 2


def test_physical_button_stops_drag_and_tares_without_automatically_reenabling(workstation):
    robot = workstation
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.DRAGGING)
    robot.wait(lambda: robot.native_calls == ["start"])
    robot.physical_teach_pub.publish(Bool(data=True))
    robot.force = (9.0, 0.0, 0.0)
    robot.pump(0.4)
    assert robot.native_calls == ["start", "stop"]
    event = WrenchStamped()
    event.header.frame_id = "base_link"
    event.header.stamp = robot.node.get_clock().now().to_msg()
    event.wrench.force.x, event.wrench.force.y, event.wrench.force.z = (
        offset + force for offset, force in zip(robot.offset, robot.force)
    )
    # The two DDS topics may arrive out of order. A delayed exit wrench
    # must not permit software drag to re-enable before the tare is applied.
    robot.physical_teach_pub.publish(Bool(data=False))
    robot.pump(0.25)
    assert robot.native_calls == ["start", "stop"]
    assert robot.calibration_events == 1
    event.header.stamp = robot.node.get_clock().now().to_msg()
    robot.teach_exit_pub.publish(event)
    robot.wait(lambda: robot.calibration_events == 2 and robot.status.actual_force_n < 0.05)
    robot.pump(0.2)
    assert robot.status.state == TractionStatus.READY
    assert robot.native_calls == ["start", "stop"]


@pytest.mark.parametrize("workflow", ["traction", "search", "unload", "hold"])
def test_physical_teach_stops_every_cartesian_workflow_and_tares_once(workstation, workflow):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    if workflow != "search":
        robot.force = (10.0 if workflow == "hold" else 20.0, 0.0, 0.0)
        robot.wait(lambda: robot.status.actual_force_n > 9.9)
    robot.call("start")
    wanted = TractionStatus.PRETENSION if workflow == "search" else TractionStatus.TRACTION
    robot.wait(lambda: robot.status.state == wanted)
    if workflow == "hold":
        robot.wait(lambda: robot.status.state == TractionStatus.POSITION_HOLD)
    elif workflow == "unload":
        robot.call("unload")
        robot.wait(lambda: robot.status.state == TractionStatus.RELEASING)
    robot.physical_teach_pub.publish(Bool(data=True))
    robot.wait(lambda: robot.status.state == TractionStatus.READY and not robot.status.calibrated)
    assert robot.calibration_events == 1
    assert not robot.status.ready
    assert robot.status.stop_reason == "PHYSICAL_TEACH_INTERRUPTED"
    robot.physical_teach_pub.publish(Bool(data=False))
    robot.force = (9.0, 0.0, 0.0)
    event = WrenchStamped()
    event.header.frame_id = "base_link"
    event.header.stamp = robot.node.get_clock().now().to_msg()
    event.wrench.force.x, event.wrench.force.y, event.wrench.force.z = (
        offset + force for offset, force in zip(robot.offset, robot.force)
    )
    robot.teach_exit_pub.publish(event)
    robot.wait(lambda: robot.calibration_events == 2 and robot.status.calibrated)
    robot.wait(lambda: robot.status.actual_force_n < 0.05)
    assert not robot.status.direction_available
    assert not robot.status.direction_locked
    calls = len(robot.switch_calls)
    robot.pump(0.3)
    assert robot.status.state == TractionStatus.READY
    assert len(robot.switch_calls) == calls
    assert robot.calibration_events == 2


def test_teach_tare_waits_for_stationary_feedback_and_uses_latest_force(workstation):
    robot = workstation
    robot.physical_teach_pub.publish(Bool(data=True))
    robot.joint_speed = 0.1
    robot.linear_speed = 0.01
    robot.force = (9.0, 0.0, 0.0)
    robot.pump(0.2)
    robot.physical_teach_pub.publish(Bool(data=False))
    event = WrenchStamped()
    event.header.frame_id = "base_link"
    event.header.stamp = robot.node.get_clock().now().to_msg()
    event.wrench.force.x, event.wrench.force.y, event.wrench.force.z = (
        offset + force for offset, force in zip(robot.offset, robot.force)
    )
    robot.teach_exit_pub.publish(event)
    robot.pump(0.2)
    assert robot.calibration_events == 1
    assert not robot.status.calibrated
    robot.force = (15.0, 0.0, 0.0)  # Force at the final pose differs from the exit frame.
    robot.joint_speed = 0.0
    robot.pump(0.2)
    assert robot.calibration_events == 1  # TCP is still moving.
    robot.linear_speed = 0.0
    robot.wait(lambda: robot.calibration_events == 2 and robot.status.actual_force_n < 0.05)
    robot.pump(0.2)
    assert robot.calibration_events == 2


def test_unconfirmed_teach_stop_preserves_fault_and_does_not_tare(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (20.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.actual_force_n > 19.0)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.switch_stop_ok = False
    robot.allow_fault = True
    robot.physical_teach_pub.publish(Bool(data=True))
    robot.wait(lambda: robot.status.state == TractionStatus.FAULT)
    robot.physical_teach_pub.publish(Bool(data=False))
    event = WrenchStamped()
    event.header.frame_id = "base_link"
    event.header.stamp = robot.node.get_clock().now().to_msg()
    event.wrench.force.x = robot.offset[0] + robot.force[0]
    event.wrench.force.y, event.wrench.force.z = robot.offset[1:]
    robot.teach_exit_pub.publish(event)
    robot.pump(0.3)
    assert robot.status.state == TractionStatus.FAULT
    assert robot.calibration_events == 1


def test_mode_change_waits_for_native_stop_confirmation(workstation):
    robot = workstation
    robot.force = (6.0, 0.0, 0.0)
    robot.call("start")
    robot.wait(lambda: robot.native_calls == ["start"])
    robot.native_stop_delay_s = 0.7
    robot.call("stop")
    robot.wait(robot.native_stop_entered.is_set)
    robot.wait(lambda: robot.status.state == TractionStatus.DRAGGING and not robot.status.ready)
    response = robot.request(robot.mode_client, SetOperationMode.Request(mode=1))
    assert not response.success
    assert not robot.status.fault_code
    robot.wait(lambda: robot.status.ready)
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.pump(0.2)
    assert robot.status.state == TractionStatus.READY
    assert robot.status.operation_mode == 1
    assert not robot.switch_calls
    assert robot.calibration_events == 1


def test_software_timeout_reset_preserves_baseline_and_never_resumes(workstation):
    robot = workstation
    robot.mode(SetOperationMode.Request.POSITION_TRACTION)
    robot.force = (8.0, 0.0, 0.0)
    robot.wait(lambda: robot.status.direction_available)
    robot.call("start")
    robot.wait(lambda: robot.status.state == TractionStatus.TRACTION)
    robot.allow_fault = True
    robot.wrench_paused = True
    robot.wait(lambda: robot.status.state == TractionStatus.FAULT)
    assert robot.status.fault_code == "WRENCH_TIMEOUT"
    response = robot.request(robot.clients["reset_transient_fault"], Trigger.Request())
    assert not response.success
    robot.wrench_paused = False
    robot.pump(0.3)
    robot.call("reset_transient_fault")
    robot.wait(lambda: robot.status.state == TractionStatus.READY)
    switch_count = len(robot.switch_calls)
    robot.pump(0.3)
    assert len(robot.switch_calls) == switch_count
    assert robot.status.calibrated
    assert not robot.status.direction_locked
    assert robot.calibration_events == 1
    assert robot.status.operation_mode == SetOperationMode.Request.POSITION_TRACTION


def test_automatic_reset_cannot_acknowledge_an_emergency(workstation):
    robot = workstation
    robot.allow_fault = True
    robot.call("emergency_stop")
    robot.wait(lambda: robot.status.state == TractionStatus.EMERGENCY_STOP)
    robot.pump(0.15)
    response = robot.request(robot.clients["reset_transient_fault"], Trigger.Request())
    assert not response.success
    assert robot.status.state == TractionStatus.EMERGENCY_STOP
    assert robot.calibration_events == 1
