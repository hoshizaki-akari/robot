#!/usr/bin/env python3
"""Record observed pedal releases, controller commands and FR5 standstill."""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from datetime import datetime
from itertools import pairwise
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FRESH_S = 0.10
STILL_S = 0.20


@dataclass(frozen=True)
class MotionSample:
    at: float
    still: bool
    joint_deg: tuple[float, ...] = ()
    valid: bool = True


def last_fresh(samples: Sequence[MotionSample], at: float) -> MotionSample | None:
    sample = next((item for item in reversed(samples) if item.at <= at), None)
    return sample if sample is not None and sample.valid and at - sample.at <= FRESH_S else None


def continuous_feedback(samples, initial, through):
    previous = initial.at
    for sample in samples:
        if initial.at < sample.at <= through:
            if not sample.valid or sample.at - previous > FRESH_S:
                return False
            previous = sample.at
    return through - previous <= FRESH_S


def observed_stops(pedal_edges, commands, joints, tcp):
    stops = []
    for (pressed_at, pressed), (released_at, released) in pairwise(pedal_edges):
        if pressed not in ((True, False), (False, True)) or released not in ((False, False), None):
            continue
        old_command = last_fresh(commands, released_at)
        old_joints = last_fresh(joints, released_at)
        old_tcp = last_fresh(tcp, released_at)
        if any(sample is None for sample in (old_command, old_joints, old_tcp)):
            continue
        if old_command.still or (old_joints.still and old_tcp.still):
            continue
        zero = next((item for item in commands if item.at >= released_at and item.valid and item.still), None)
        if zero is None or not continuous_feedback(commands, old_command, zero.at):
            continue
        next_press = next((at for at, state in pedal_edges if at > released_at and state in (
            (True, False), (False, True), (True, True)
        )), math.inf)
        next_command = next((item.at for item in commands if item.at > zero.at and not item.still), math.inf)
        cutoff = min(next_press, next_command)
        if zero.at >= cutoff:
            continue

        still_since = None
        previous = None
        events = sorted(
            [(item.at, 0, item) for item in joints if zero.at <= item.at < cutoff]
            + [(item.at, 1, item) for item in tcp if zero.at <= item.at < cutoff]
        )
        latest = [None, None]
        for at, source, sample in events:
            latest[source] = sample
            if previous is not None and at - previous > FRESH_S:
                still_since = None
            previous = at
            if not all(item is not None and item.valid and item.still and at - item.at <= FRESH_S
                       for item in latest):
                still_since = None
                continue
            if still_since is None:
                still_since = at
            if at - still_since < STILL_S:
                continue
            if not (continuous_feedback(joints, old_joints, at) and
                    continuous_feedback(tcp, old_tcp, at) and continuous_feedback(commands, zero, at)):
                break
            excursion = [0.0] * 6
            for joint in joints:
                if released_at <= joint.at <= at:
                    for axis, (start, angle) in enumerate(zip(old_joints.joint_deg, joint.joint_deg)):
                        excursion[axis] = max(excursion[axis], abs(angle - start))
            stops.append({
                "trigger": "pedal_disconnect" if released is None else "pedal_release",
                "direction": "increase" if pressed[0] else "decrease",
                "press_duration_s": round(released_at - pressed_at, 4),
                "pedal_to_zero_command_s": round(zero.at - released_at, 4),
                "pedal_to_first_sustained_standstill_s": round(still_since - released_at, 4),
                "peak_joint_excursion_deg": [round(value, 4) for value in excursion],
            })
            break
    return stops


def vector_norm(vector):
    return math.hypot(vector.x, vector.y, vector.z)


def capture(seconds):
    import rclpy
    from fairino_msgs.msg import PoseTwist
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import JointState

    sys.path.insert(0, str(ROOT))
    from backend.hold_input import LinuxFootPedal

    started = time.monotonic()
    joints, tcp, commands, pedal_edges = [], [], [], []
    pedal = LinuxFootPedal(os.environ.get("FR5_FOOT_PEDAL_DEVICE"))

    def timestamp():
        return time.monotonic() - started

    def on_joints(message):
        if (len(message.position) == len(message.velocity) == 6 and
                all(math.isfinite(value) for value in (*message.position, *message.velocity))):
            joints.append(MotionSample(timestamp(), math.hypot(*message.velocity) <= 0.02,
                                       tuple(map(math.degrees, message.position))))
        else:
            joints.append(MotionSample(timestamp(), False, valid=False))

    def on_tcp(message):
        linear = vector_norm(message.twist.linear)
        angular = vector_norm(message.twist.angular)
        tcp.append(MotionSample(timestamp(), linear <= 0.002 and angular <= 0.02,
                                valid=math.isfinite(linear) and math.isfinite(angular)))

    def on_command(message):
        linear = vector_norm(message.twist.linear)
        angular = vector_norm(message.twist.angular)
        commands.append(MotionSample(timestamp(), linear == 0 and angular == 0,
                                     valid=math.isfinite(linear) and math.isfinite(angular)))

    def on_pedal():
        state = pedal.read()
        if pedal.interrupted and state not in ((False, False), None):
            # A lost event or a between-sample re-press invalidates that transition.
            state = (True, True)
        if not pedal_edges or pedal_edges[-1][1] != state:
            pedal_edges.append((timestamp(), state))

    rclpy.init()
    node = rclpy.create_node("fr5_pedal_stop_capture")
    try:
        node.create_subscription(JointState, "/joint_states", on_joints, 10)
        node.create_subscription(PoseTwist, "/controller_manager/ee_state", on_tcp, 10)
        node.create_subscription(TwistStamped, "/controller_manager/command_cart_vel_stamped", on_command, 10)
        node.create_timer(0.005, on_pedal)
        while timestamp() < seconds:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        pedal.close()
        node.destroy_node()
        rclpy.shutdown()

    return {
        "duration_s": round(timestamp(), 4),
        "pedal_edges": pedal_edges,
        "feedback_messages": {"joints": len(joints), "tcp": len(tcp), "commands": len(commands)},
        "motion_commands": sum(item.valid and not item.still for item in commands),
        "observed_stops": observed_stops(pedal_edges, commands, joints, tcp),
        "trace": {key: [asdict(sample) for sample in samples] for key, samples in
                  (("joints", joints), ("tcp", tcp), ("commands", commands))},
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=15.0)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")
    now = datetime.now().astimezone()
    output = args.output or (ROOT / "debug" / "environment_checks" /
                             now.strftime("%Y%m%d") / now.strftime("pedal_stop_%H%M%S_%f.json"))
    print(f"正在采集，持续 {args.seconds:g} 秒", flush=True)
    result = capture(args.seconds)
    result["captured_at"] = now.isoformat(timespec="seconds")
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="utf-8") as handle:
        json.dump(result, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    print(f"采集记录 {output.resolve()}")
    print(f"踏板状态 {len(result['pedal_edges'])} 条，观察到有效停车 {len(result['observed_stops'])} 次")
    if not result["observed_stops"]:
        print("本次没有完整的实体运动停车样本，无法得到停稳耗时和余量。")


if __name__ == "__main__":
    main()
