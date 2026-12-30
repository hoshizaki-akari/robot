"""Exclusive press ownership and device-level detection for hold-to-move."""

from __future__ import annotations

import fcntl
import logging
import os
import re
import stat
import struct
import time
from collections import OrderedDict
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

logger = logging.getLogger(__name__)
INPUT_LEASE_S = 0.30
MAX_PACKET_AGE_MS = 300
PEDAL_RECOVERY_WINDOW_S = 1.25
PEDAL_RECOVERY_STABLE_S = 0.12
LEFT, RIGHT = 2, 3  # Linux EV_KEY KEY_1 and KEY_2.
INPUT_EVENT = struct.Struct("@llHHi")
SECONDARY_KEYBOARD_INTERFACE = re.compile(r"-if[0-9a-f]{2}(?=-event-kbd$)", re.IGNORECASE)


@dataclass(frozen=True)
class HoldFeedback:
    healthy: bool = False
    ready: bool = False
    reverse_available: bool = False
    stop_sequence: int = 0
    normal_handoff: bool = False
    motion_active: bool = False
    stop_reason: str = ""
    unhealthy_reason: str = ""
    recovery_axis: tuple[float, float, float] | None = None
    recovery_motion_locked: bool = False
    recovery_state_allowed: bool = False
    recovery_forward_available: bool = False
    recovery_status_at: float = 0.0

    def permits(self, direction: int) -> bool:
        return (
            self.healthy and self.ready
            and (direction > 0 or self.reverse_available)
        )


@dataclass
class PedalRecovery:
    direction: int
    axis: tuple[float, float, float]
    stop_sequence: int
    deadline: float
    ready_since: float | None = None
    first_ready_status_at: float = 0.0


class LinuxFootPedal:
    """Read the current key bitmap from one USB input device.

    Reading the bitmap also detects device removal and does not depend on a
    keyup event or the OS keyboard repeat setting.
    """

    def __init__(self, path: str | None = None) -> None:
        self._configured_path = Path(path) if path else None
        self._path: Path | None = None
        self._fd: int | None = None
        self._pressed_bits = 0
        self.interrupted = False

    def _find_path(self) -> Path | None:
        if self._configured_path is not None:
            return self._configured_path
        candidates = [
            path for path in Path("/dev/input/by-id").glob("*-event-kbd")
            if "cm6k" in path.name.lower()
        ]
        if len(candidates) == 1:
            return candidates[0]
        # A CM6K exposes the same USB identity on its primary keyboard and
        # extra HID interfaces. The primary sends the programmed digit keys.
        primary_names = {SECONDARY_KEYBOARD_INTERFACE.sub("", path.name) for path in candidates}
        if len(primary_names) == 1:
            return next((path for path in candidates if path.name in primary_names), None)
        return None

    def close(self) -> None:
        if self._fd is not None:
            os.close(self._fd)
        self._fd = None
        self._path = None
        self._pressed_bits = 0

    @staticmethod
    def _bitmap(fd: int, operation: int) -> int:
        # _IOR('E', operation, one byte) is enough for KEY_1 and KEY_2.
        result = bytearray(1)
        fcntl.ioctl(fd, 0x80014500 | operation, result, True)
        return result[0]

    def _check_edges(self, fd: int) -> None:
        # A release or a chord can occur entirely between two bitmap reads.
        # Inspect queued edges as well; after a dropped event require re-arming.
        for _ in range(4):
            try:
                events = os.read(fd, 64 * INPUT_EVENT.size)
            except BlockingIOError:
                return
            if not events or len(events) % INPUT_EVENT.size:
                raise OSError("pedal event stream disconnected")
            for _, _, event_type, code, value in INPUT_EVENT.iter_unpack(events):
                if event_type == 0 and code == 3:  # SYN_DROPPED
                    self.interrupted = True
                if event_type != 1 or code not in (LEFT, RIGHT) or value not in (0, 1):
                    continue
                if value == 0:
                    self.interrupted = True
                    self._pressed_bits &= ~(1 << code)
                else:
                    self._pressed_bits |= 1 << code
                    if self._pressed_bits == (1 << LEFT) | (1 << RIGHT):
                        self.interrupted = True
        self.interrupted = True

    def read(self) -> tuple[bool, bool] | None:
        self.interrupted = False
        try:
            if self._fd is None:
                path = self._find_path()
                if path is None:
                    return None
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
                self._fd, self._path = fd, path
                supported = self._bitmap(fd, 0x21)  # EVIOCGBIT(EV_KEY)
                keys = (1 << LEFT) | (1 << RIGHT)
                if supported & keys != keys:
                    self.close()
                    return None
            fd, path = self._fd, self._path
            assert fd is not None and path is not None
            device = os.fstat(fd)
            if not stat.S_ISCHR(device.st_mode) or not os.path.samestat(device, path.stat()):
                self.close()
                return None
            self._check_edges(fd)
            pressed = self._bitmap(fd, 0x18)  # EVIOCGKEY
            self._pressed_bits = pressed & ((1 << LEFT) | (1 << RIGHT))
            return bool(pressed & (1 << LEFT)), bool(pressed & (1 << RIGHT))
        except OSError:
            self.close()
            return None


class HoldInput:
    """Arbitrate one held input. Calls are confined to the web event loop."""

    def __init__(self, now: Callable[[], float] = time.monotonic,
                 wall: Callable[[], float] = time.time, *, supervised_pedal: bool = False) -> None:
        self._now = now
        self._wall = wall
        self.page: str | None = None
        self.page_until = 0.0
        self.presence_sequence: OrderedDict[str, int] = OrderedDict()
        self.press_challenges: OrderedDict[int, float] = OrderedDict()
        self.supervised_pedal = supervised_pedal
        self.pedal_watches: dict[str, float] = {}
        self.retired: OrderedDict[str, None] = OrderedDict()
        self.web_press: str | None = None
        self.web_until = 0.0
        self._web_last_accepted_at = 0.0
        self._web_last_received_at = 0.0
        self._web_last_rejection = "none"
        self.owner: str | None = None
        self.owner_stop_sequence = 0
        self.direction = 0
        self.pedal_armed = False
        self.pending_pedal: tuple[int, float, int] | None = None
        self.pedal_recovery: PedalRecovery | None = None
        self.pedal_recovery_used = False
        self.pedal_motion_axis: tuple[float, float, float] | None = None
        self.resume_direction: tuple[float, float, float] | None = None
        self.last_pedal_release_at = float("-inf")
        self.stop_reason = "HOLD_RELEASED"
        self.pedal: tuple[bool, bool] | None = None

    @property
    def pedal_connected(self) -> bool:
        return self.pedal is not None

    def _deadline(self, timestamp_ms: int) -> float | None:
        age = self._wall() * 1000 - timestamp_ms
        if not -100 <= age < MAX_PACKET_AGE_MS:
            return None
        remaining = min(INPUT_LEASE_S, (MAX_PACKET_AGE_MS - age) / 1000)
        return self._now() + remaining

    def _retire(self, press_id: str) -> None:
        self.retired[press_id] = None
        self.retired.move_to_end(press_id)
        if len(self.retired) > 256:
            self.retired.popitem(last=False)

    def stop(self, reason: str = "HOLD_RELEASED") -> None:
        if self.direction:
            self.stop_reason = reason
        if self.web_press is not None:
            self._retire(self.web_press)
        self.owner = None
        self.direction = 0
        self.web_press = None
        self.pedal_armed = False
        self.pending_pedal = None
        self.pedal_recovery = None
        self.pedal_motion_axis = None
        self.resume_direction = None

    def _expire(self, feedback: HoldFeedback) -> None:
        now = self._now()
        if self.page is not None and now >= self.page_until:
            self.release_page(self.page)
        if not feedback.healthy and self.pedal_recovery is None:
            self.stop("HOLD_FEEDBACK_LOST")
        elif self.owner == "web" and now >= self.web_until:
            logger.warning(
                "HOLD_INPUT_TIMEOUT accepted_gap_ms=%.0f received_gap_ms=%.0f "
                "lease_overdue_ms=%.0f last_rejection=%s",
                1000 * (now - self._web_last_accepted_at),
                1000 * (now - self._web_last_received_at),
                1000 * (now - self.web_until), self._web_last_rejection,
            )
            self.stop("HOLD_INPUT_TIMEOUT")
        elif self.owner is not None and feedback.stop_sequence != self.owner_stop_sequence:
            self.stop("HOLD_SESSION_ENDED")

    def watch_pedal(self, page_id: str, challenge_at: float) -> None:
        deadline = challenge_at + INPUT_LEASE_S
        if self._now() < deadline and (page_id in self.pedal_watches or self.active_page() == page_id):
            if not self._pedal_page_available() and (
                    self.owner == "pedal" or self.pending_pedal or self.pedal_recovery):
                self.stop("HOLD_PAGE_LINK_LOST")
            self.pedal_watches[page_id] = deadline

    def close_pedal_watch(self, page_id: str) -> None:
        self.pedal_watches.pop(page_id, None)
        if self.supervised_pedal and not self._pedal_page_available() and (
                self.owner == "pedal" or self.pending_pedal is not None or self.pedal_recovery is not None):
            self.stop("HOLD_PAGE_LINK_LOST")

    def _pedal_page_available(self) -> bool:
        return (any(self._now() < deadline for deadline in self.pedal_watches.values())
                if self.supervised_pedal else self.page is not None)

    def active_page(self) -> str | None:
        return self.page if self._now() < self.page_until else None

    def release_page(self, page_id: str) -> bool:
        if self.page != page_id:
            return False
        self.page = None
        self.press_challenges.clear()
        if not self.supervised_pedal or self.owner == "web":
            self.stop("HOLD_PAGE_LINK_LOST")
        return True

    def _claim_page(self, page_id: str, deadline: float) -> bool:
        active = self.active_page()
        if active is not None and active != page_id:
            return False
        if active is None:
            if not self.supervised_pedal or self.owner == "web":
                self.stop("HOLD_PAGE_LINK_LOST")
            self.press_challenges.clear()
        self.page = page_id
        self.page_until = deadline if active is None else max(self.page_until, deadline)
        return True

    def stream_presence(self, page_id: str, challenge_at: float) -> bool:
        deadline = challenge_at + INPUT_LEASE_S
        return self._now() < deadline and self._claim_page(page_id, deadline)

    def issue_press_challenge(self, page_id: str, challenge: int, issued_at: float) -> None:
        if self.active_page() != page_id:
            return
        self.press_challenges[challenge] = issued_at + INPUT_LEASE_S
        while self.press_challenges and next(iter(self.press_challenges.values())) <= issued_at:
            self.press_challenges.popitem(last=False)

    def owns_web_press(self, page_id: str, press_id: str, direction: int) -> bool:
        return (self.active_page() == page_id and self.owner == "web" and self.web_press == press_id
                and self.direction == direction and self._now() < self.web_until)

    def presence(self, page_id: str, sequence: int, visible: bool, timestamp_ms: int) -> bool:
        deadline = self._deadline(timestamp_ms) if visible else None
        if visible and deadline is None:
            return False
        if sequence <= self.presence_sequence.get(page_id, -1):
            return False
        self.presence_sequence[page_id] = sequence
        self.presence_sequence.move_to_end(page_id)
        if len(self.presence_sequence) > 64:
            self.presence_sequence.popitem(last=False)
        if deadline is not None:
            return self._claim_page(page_id, deadline)
        self.release_page(page_id)
        return True

    def web(self, action: str, direction: int, press_id: str, page_id: str,
            timestamp_ms: int, feedback: HoldFeedback, *, stream_challenge: int | None = None) -> bool:
        if action == "stop":
            self._retire(press_id)
            if self.owner == "web" and self.web_press == press_id:
                self.stop()
            return True
        tracked = self.owner == "web" and self.web_press == press_id
        if tracked:
            self._web_last_received_at = self._now()
        self._expire(feedback)
        deadline = (self._deadline(timestamp_ms) if stream_challenge is None
                    else self.press_challenges.get(stream_challenge))
        if self.page != page_id or deadline is None or deadline <= self._now() or press_id in self.retired:
            if tracked and self.owner == "web":
                self._web_last_rejection = (
                    "page_changed" if self.page != page_id else
                    "unknown_or_stale_challenge" if deadline is None else
                    "expired_challenge" if deadline <= self._now() else "retired_press"
                )
            return False
        if action == "keepalive":
            if self.owner != "web" or self.web_press != press_id or self.direction != direction:
                if tracked and self.owner == "web":
                    self._web_last_rejection = "press_or_direction_mismatch"
                return False
            self.web_until = max(self.web_until, deadline)
            self._web_last_accepted_at = self._now()
            self._web_last_rejection = "none"
            return True
        if self.owner == "web" and direction == self.direction:
            if self.web_press == press_id:
                self.web_until = max(self.web_until, deadline)
                return True
            self._retire(press_id)
            return False
        if self.owner is not None or (self.pedal is not None and any(self.pedal)):
            self.stop("HOLD_INPUT_CONFLICT")
            self._retire(press_id)
            return False
        if not feedback.permits(direction):
            self._retire(press_id)
            return False
        self.owner, self.direction, self.web_press = "web", direction, press_id
        self.owner_stop_sequence = feedback.stop_sequence
        self.web_until = deadline
        self._web_last_accepted_at = self._web_last_received_at = self._now()
        self._web_last_rejection = "none"
        return True

    def _recover_pedal(self, feedback: HoldFeedback, same_press: bool) -> bool:
        now = self._now()
        if self.pedal_recovery is None:
            if self.owner != "pedal" or not same_press or self.pedal_recovery_used:
                return False
            if (feedback.healthy and feedback.stop_sequence == self.owner_stop_sequence
                    and feedback.recovery_motion_locked):
                self.pedal_motion_axis = feedback.recovery_axis
            stopped_on_feedback = (
                feedback.stop_sequence == self.owner_stop_sequence + 1
                and feedback.stop_reason == "HOLD_FEEDBACK_LOST"
            )
            if (self.pedal_motion_axis is None or not feedback.recovery_state_allowed
                    or not self._pedal_page_available()
                    or (feedback.healthy and not stopped_on_feedback)):
                return False
            recovery = PedalRecovery(
                self.direction, self.pedal_motion_axis, self.owner_stop_sequence,
                now + PEDAL_RECOVERY_WINDOW_S,
            )
            self.stop("HOLD_FEEDBACK_LOST")
            self.pedal_recovery = recovery
            self.pedal_recovery_used = True
            return True

        recovery = self.pedal_recovery
        stopped_on_feedback = (
            feedback.stop_sequence == recovery.stop_sequence + 1
            and feedback.stop_reason == "HOLD_FEEDBACK_LOST"
        )
        if (not same_press or not self._pedal_page_available() or now >= recovery.deadline
                or not feedback.recovery_state_allowed
                or (feedback.stop_sequence != recovery.stop_sequence and not stopped_on_feedback)
                or (stopped_on_feedback and feedback.recovery_axis != recovery.axis)
                or (stopped_on_feedback and recovery.direction > 0 and not feedback.recovery_forward_available)):
            self.stop()
            return False
        if not stopped_on_feedback or not feedback.permits(recovery.direction) or feedback.motion_active:
            recovery.ready_since = None
            return True
        if recovery.ready_since is None:
            recovery.ready_since = now
            recovery.first_ready_status_at = feedback.recovery_status_at
        elif (now - recovery.ready_since >= PEDAL_RECOVERY_STABLE_S
              and feedback.recovery_status_at > recovery.first_ready_status_at):
            self.owner = "pedal"
            self.direction = recovery.direction
            self.owner_stop_sequence = feedback.stop_sequence
            self.resume_direction = recovery.axis
            self.pedal_recovery = None
        return True

    def poll(self, pressed: tuple[bool, bool] | None, feedback: HoldFeedback,
             *, interrupted: bool = False) -> int:
        before, self.pedal = self.pedal, pressed
        if pressed == (False, False):
            self.pedal_recovery_used = False
        same_press = not interrupted and pressed == before and pressed in ((True, False), (False, True))
        if self._recover_pedal(feedback, same_press):
            return self.direction
        self._expire(feedback)
        physical_release = self.owner == "pedal" and pressed == (False, False)
        if interrupted and not physical_release and (self.owner is not None or pressed != (False, False)):
            self.stop("HOLD_PEDAL_INTERRUPTED")
        if pressed is None:
            if self.owner != "web" and (before is not None or self.owner == "pedal"):
                self.stop("HOLD_PEDAL_DISCONNECTED")
            return self.direction
        if not feedback.healthy:
            self.stop("HOLD_FEEDBACK_LOST")
        elif self.owner != "web" and not self._pedal_page_available():
            self.stop("HOLD_PAGE_LINK_LOST")
        elif pressed == (False, False):
            if self.owner == "pedal" or self.pending_pedal is not None:
                self.stop()
            if physical_release:
                self.last_pedal_release_at = self._now()
            self.pedal_armed = True
        elif pressed == (True, True) or (self.owner == "web" and pressed != before):
            self.stop("HOLD_INPUT_CONFLICT")
        elif pressed != before:
            armed = self.pedal_armed
            self.stop("HOLD_INPUT_CONFLICT")
            direction = 1 if pressed[0] else -1
            if armed and feedback.permits(direction):
                self.owner = "pedal"
                self.direction = direction
                self.owner_stop_sequence = feedback.stop_sequence
            elif (armed and (feedback.normal_handoff or
                            (feedback.motion_active and self._now() - self.last_pedal_release_at < 0.35))
                  and (direction > 0 or feedback.reverse_available)):
                self.pending_pedal = (direction, self._now() + 0.35, feedback.stop_sequence)
        elif self.pending_pedal is not None:
            direction, deadline, sequence = self.pending_pedal
            same_handoff = feedback.stop_sequence == sequence or (
                feedback.stop_sequence == sequence + 1 and feedback.stop_reason == "HOLD_RELEASED")
            if self._now() >= deadline or not same_handoff:
                self.pending_pedal = None
            elif feedback.permits(direction):
                self.owner = "pedal"
                self.direction = direction
                self.owner_stop_sequence = feedback.stop_sequence
                self.pending_pedal = None
            elif not (feedback.normal_handoff or feedback.motion_active):
                self.pending_pedal = None
        return self.direction
