"""The hold input fails closed on delayed, missing, or inconsistent inputs."""

import asyncio
import json
import os
import subprocess
import sys
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

from fastapi import Request, Response, WebSocketDisconnect

import app
from backend.hold_input import HoldFeedback, HoldInput, LinuxFootPedal


class UniversalDigitBackendTest(unittest.IsolatedAsyncioTestCase):
    def test_fresh_process_defaults_to_digits_and_allows_legacy_override(self):
        # Importing the app constructs the API without entering its ROS lifespan.
        root = Path(app.__file__).resolve().parent
        probe = ("import app; state = app._workstation_state(); "
                 "print(state['hold_input_mode'], 'pedal_connected' in state)")
        for setting, expected in ((None, "digits False"), ("device", "device True")):
            with self.subTest(setting=setting):
                env = os.environ.copy()
                env.pop("FR5_HOLD_INPUT_MODE", None)
                if setting is not None:
                    env["FR5_HOLD_INPUT_MODE"] = setting
                run = subprocess.run([sys.executable, "-c", probe], cwd=root, env=env,
                                     capture_output=True, text=True, check=True, timeout=20)
                self.assertEqual(expected, run.stdout.strip())

    async def test_digits_mode_never_reads_native_keyboard_in_parallel(self):
        from unittest.mock import MagicMock
        with patch.object(app, "HOLD_INPUT_MODE", "digits"), \
             patch.object(app, "LinuxFootPedal", side_effect=AssertionError("native reader opened")), \
             patch.object(app, "bridge", MagicMock()) as bridge, \
             patch.object(app, "hold_input", MagicMock()) as control, \
             patch.object(app.asyncio, "sleep", AsyncMock(side_effect=asyncio.CancelledError)):
            bridge.snapshot.return_value = {}
            self.assertEqual({"hold_input_mode": "digits"}, app._workstation_state())
            with self.assertRaises(asyncio.CancelledError):
                await app._poll_hold_input()
            control.poll.assert_called_once_with(None, bridge.hold_feedback.return_value, interrupted=False)


class LinuxFootPedalDiscoveryTest(unittest.TestCase):
    def test_primary_selected_when_one_cm6k_has_two_keyboard_interfaces(self):
        primary = Path("usb-SayoDevice_CM6K_A-event-kbd")
        secondary = Path("usb-SayoDevice_CM6K_A-if01-event-kbd")
        with patch.object(Path, "glob", return_value=[secondary, primary]):
            self.assertEqual(primary, LinuxFootPedal()._find_path())

    def test_different_cm6k_devices_need_an_explicit_selection(self):
        first = Path("usb-SayoDevice_CM6K_A-event-kbd")
        second = Path("usb-SayoDevice_CM6K_B-if01-event-kbd")
        with patch.object(Path, "glob", return_value=[first, second]):
            self.assertIsNone(LinuxFootPedal()._find_path())
            self.assertEqual(second, LinuxFootPedal(str(second))._find_path())


class HoldInputTest(unittest.TestCase):
    def setUp(self) -> None:
        self.now = 500.0
        self.input = HoldInput(now=lambda: self.now, wall=lambda: self.now)
        self.healthy = HoldFeedback(healthy=True, ready=True, reverse_available=True)
        self.presence(1)

    def presence(self, sequence: int, visible: bool = True) -> None:
        self.input.presence("page", sequence, visible, int(self.now * 1000))

    def web(self, action: str, direction: int = 1, press_id: str = "press") -> bool:
        return self.input.web(
            action, direction, press_id, "page", int(self.now * 1000), self.healthy
        )

    def test_pedal_unplug_stops_and_reconnect_held_does_not_restart(self):
        self.assertEqual(0, self.input.poll((False, False), self.healthy))
        self.assertEqual(1, self.input.poll((True, False), self.healthy))
        self.assertEqual(0, self.input.poll(None, self.healthy))
        self.assertFalse(self.input.pedal_connected)
        self.assertEqual(0, self.input.poll((True, False), self.healthy))
        self.assertEqual(0, self.input.poll((False, False), self.healthy))
        self.assertEqual(1, self.input.poll((True, False), self.healthy))
        self.assertEqual(0, self.input.poll((False, False), self.healthy))

    def test_both_pedals_stop_and_both_must_release(self):
        self.input.poll((False, False), self.healthy)
        self.assertEqual(-1, self.input.poll((False, True), self.healthy))
        self.assertEqual(0, self.input.poll((True, True), self.healthy))
        self.assertEqual(0, self.input.poll((True, False), self.healthy))
        self.input.poll((False, False), self.healthy)
        self.assertEqual(1, self.input.poll((True, False), self.healthy))

    def test_stop_received_before_start_retires_the_press(self):
        self.assertTrue(self.web("stop", 0))
        self.assertFalse(self.web("start"))
        self.assertFalse(self.web("keepalive"))
        self.assertEqual(0, self.input.direction)
        self.assertTrue(self.web("start", press_id="new"))
        self.assertEqual(1, self.input.direction)
        self.assertTrue(self.web("stop", 0))
        self.assertEqual(1, self.input.direction)

    def test_late_focus_heartbeat_does_not_override_blur(self):
        self.input.poll((False, False), self.healthy)
        self.assertEqual(1, self.input.poll((True, False), self.healthy))
        self.presence(3, False)
        self.presence(2)
        self.assertEqual(0, self.input.direction)
        self.assertIsNone(self.input.page)
        self.presence(4)
        self.assertEqual(0, self.input.poll((True, False), self.healthy))

    def test_missing_web_lease_stops_despite_foreground_page(self):
        self.assertTrue(self.web("start"))
        self.now += 0.2
        self.presence(2)
        self.assertEqual(1, self.input.poll(None, self.healthy))
        self.now += 0.11
        self.assertEqual(0, self.input.poll(None, self.healthy))
        self.assertFalse(self.web("keepalive"))
        self.assertTrue(self.web("start", press_id="fresh"))

    def test_web_expiry_logs_last_rejected_challenge_without_extending_lease(self):
        self.input.issue_press_challenge("page", 5, self.now)
        self.assertTrue(self.input.web("start", 1, "press", "page", int(self.now * 1000),
                                       self.healthy, stream_challenge=5))
        self.now += 0.20
        self.presence(2)
        self.assertFalse(self.input.web("keepalive", 1, "press", "page", int(self.now * 1000),
                                       self.healthy, stream_challenge=999))
        self.now += 0.11
        with self.assertLogs("backend.hold_input", level="WARNING") as logs:
            self.assertEqual(0, self.input.poll(None, self.healthy))
        self.assertIn("unknown_or_stale_challenge", logs.output[0])
        self.assertIn("HOLD_INPUT_TIMEOUT", logs.output[0])
        self.assertIn("accepted_gap_ms=310", logs.output[0])

    def test_page_and_pedal_overlap_stop_instead_of_reversing(self):
        self.input.poll((False, False), self.healthy)
        self.assertTrue(self.web("start"))
        self.assertEqual(0, self.input.poll((False, True), self.healthy))
        self.assertFalse(self.web("keepalive"))
        self.assertEqual(0, self.input.poll((False, True), self.healthy))
        self.input.poll((False, False), self.healthy)
        self.assertEqual(-1, self.input.poll((False, True), self.healthy))
        self.assertFalse(self.web("start", press_id="new"))
        self.assertEqual(0, self.input.direction)

    def test_stale_start_rejected_and_fault_does_not_rearm_held_pedal(self):
        self.assertFalse(self.input.web("start", 1, "x", "page", 490_000, self.healthy))
        self.input.poll((False, False), self.healthy)
        self.assertEqual(1, self.input.poll((True, False), self.healthy))
        self.assertEqual(0, self.input.poll((True, False), HoldFeedback()))
        self.assertEqual(0, self.input.poll((True, False), self.healthy))

    def test_pedal_release_between_samples_revokes_old_press(self):
        self.input.poll((False, False), self.healthy)
        self.assertEqual(1, self.input.poll((True, False), self.healthy))
        self.assertEqual(0, self.input.poll((True, False), self.healthy, interrupted=True))
        self.assertEqual(0, self.input.poll((True, False), self.healthy))
        self.input.poll((False, False), self.healthy)
        self.assertEqual(1, self.input.poll((True, False), self.healthy))

    def test_pedal_tap_between_samples_revokes_web_press(self):
        self.input.poll((False, False), self.healthy)
        self.assertTrue(self.web("start"))
        self.assertEqual(0, self.input.poll((False, False), self.healthy, interrupted=True))
        self.assertFalse(self.web("keepalive"))
        self.assertTrue(self.web("start", press_id="new"))

    def test_delayed_keepalive_does_not_extend_the_sender_deadline(self):
        self.assertTrue(self.web("start"))
        self.now += 0.23
        self.presence(2)
        self.assertTrue(self.input.web("keepalive", 1, "press", "page", 500_020, self.healthy))
        self.now += 0.10
        self.assertEqual(0, self.input.poll(None, self.healthy))
        self.assertFalse(self.web("keepalive"))

    def test_delayed_foreground_presence_cannot_extend_pedal_motion(self):
        self.input.poll((False, False), self.healthy)
        self.assertEqual(1, self.input.poll((True, False), self.healthy))
        self.now += 0.23
        self.assertTrue(self.input.presence("page", 2, True, 500_020))
        self.now += 0.10
        self.assertEqual(0, self.input.poll((True, False), self.healthy))
        self.assertFalse(self.input.presence("page", 3, True, 500_020))

    def test_completion_retires_old_web_press_before_the_next_start(self):
        self.assertTrue(self.web("start"))
        completed = HoldFeedback(healthy=True, ready=True, reverse_available=True, stop_sequence=1)
        stamp = int(self.now * 1000)
        self.assertFalse(self.input.web("keepalive", 1, "press", "page", stamp, completed))
        self.assertTrue(self.input.web("start", 1, "new", "page", stamp, completed))
        self.assertEqual(1, self.input.poll(None, completed))

    def test_completion_of_pedal_motion_requires_release_before_another_press(self):
        self.input.poll((False, False), self.healthy)
        self.assertEqual(1, self.input.poll((True, False), self.healthy))
        completed = HoldFeedback(healthy=True, ready=True, stop_sequence=1)
        self.assertEqual(0, self.input.poll((True, False), completed))
        self.assertEqual(0, self.input.poll((True, False), completed))
        self.input.poll((False, False), completed)
        self.assertEqual(1, self.input.poll((True, False), completed))

    def test_same_physical_hold_resumes_once_after_new_confirmed_feedback(self):
        axis = (0.0, 1.0, 0.0)
        active = HoldFeedback(healthy=True, motion_active=True, recovery_axis=axis,
                              recovery_motion_locked=True, recovery_state_allowed=True)
        for pedal, direction, loss_from_manager in (((True, False), 1, False), ((False, True), -1, True)):
            with self.subTest(direction=direction):
                self.setUp()
                self.input.poll((False, False), self.healthy)
                self.assertEqual(direction, self.input.poll(pedal, self.healthy))
                self.assertEqual(direction, self.input.poll(pedal, active))
                confirmed = HoldFeedback(
                    healthy=True, ready=True, reverse_available=True, stop_sequence=1,
                    stop_reason="HOLD_FEEDBACK_LOST", recovery_axis=axis, recovery_state_allowed=True,
                    recovery_forward_available=direction > 0, recovery_status_at=self.now,
                )
                first_loss = confirmed if loss_from_manager else replace(active, healthy=False, motion_active=False)
                self.assertEqual(0, self.input.poll(pedal, first_loss))
                self.assertEqual("HOLD_FEEDBACK_LOST", self.input.stop_reason)
                self.now += 0.04
                self.assertEqual(0, self.input.poll(pedal, confirmed))
                self.now += 0.13
                self.assertEqual(0, self.input.poll(pedal, confirmed))  # One cached READY is insufficient.
                self.assertEqual(direction, self.input.poll(pedal, replace(confirmed, recovery_status_at=self.now)))
                self.assertEqual(axis, self.input.resume_direction)
                self.assertEqual(0, self.input.poll(pedal, replace(confirmed, stop_sequence=2)))
                self.assertIsNone(self.input.pedal_recovery)

    def test_feedback_retry_cancels_on_release_timeout_fault_or_axis_change(self):
        axis = (1.0, 0.0, 0.0)
        active = HoldFeedback(healthy=True, motion_active=True, recovery_axis=axis,
                              recovery_motion_locked=True, recovery_state_allowed=True)
        ready = HoldFeedback(healthy=True, ready=True, stop_sequence=1, stop_reason="HOLD_FEEDBACK_LOST",
                             recovery_axis=axis, recovery_state_allowed=True, recovery_forward_available=True)
        pedal = (True, False)
        for cancellation in ("release", "timeout", "fault", "axis", "unplug", "edge", "page", "wrong_stop"):
            with self.subTest(cancellation=cancellation):
                self.setUp()
                self.input.poll((False, False), self.healthy)
                self.input.poll(pedal, self.healthy)
                self.input.poll(pedal, active)
                self.input.poll(pedal, replace(active, healthy=False))
                self.assertIsNotNone(self.input.pedal_recovery)
                if cancellation == "release":
                    self.input.poll((False, False), ready)
                elif cancellation == "timeout":
                    self.now += 1.3
                    self.presence(2)
                    self.input.poll(pedal, ready)
                elif cancellation == "fault":
                    self.input.poll(pedal, replace(ready, recovery_state_allowed=False))
                elif cancellation == "axis":
                    self.input.poll(pedal, replace(ready, recovery_axis=(0.0, 1.0, 0.0)))
                elif cancellation == "unplug":
                    self.input.poll(None, ready)
                elif cancellation == "edge":
                    self.input.poll(pedal, ready, interrupted=True)
                elif cancellation == "page":
                    self.input.release_page("page")
                else:
                    self.input.poll(pedal, replace(ready, stop_reason="HOLD_INTENT_LOST"))
                self.assertIsNone(self.input.pedal_recovery)
                self.assertEqual(0, self.input.direction)

    def test_stream_lease_is_exclusive_and_uses_original_challenge_deadline(self):
        self.now += 0.31
        challenge_at = self.now
        self.assertTrue(self.input.stream_presence("workstation", challenge_at))
        self.assertFalse(self.input.stream_presence("other", challenge_at))
        self.assertFalse(self.input.release_page("other"))
        self.now += 0.31
        self.assertFalse(self.input.stream_presence("workstation", challenge_at))
        self.assertTrue(self.input.stream_presence("other", self.now))

    def test_stream_press_survives_clock_skew_and_stops_when_its_token_expires(self):
        self.input.issue_press_challenge("page", 5, self.now)
        old_browser_time = int(self.now * 1000) - 1500
        self.assertFalse(self.input.web("start", 1, "legacy", "page", old_browser_time, self.healthy))
        self.assertTrue(self.input.web("start", 1, "press", "page", old_browser_time,
                                       self.healthy, stream_challenge=5))
        self.now += 0.20
        self.assertTrue(self.input.stream_presence("page", self.now))
        self.input.issue_press_challenge("page", 6, self.now)
        self.assertTrue(self.input.web("keepalive", 1, "press", "page", old_browser_time,
                                       self.healthy, stream_challenge=6))
        self.now += 0.15
        self.assertFalse(self.input.web("keepalive", 1, "press", "page", old_browser_time,
                                        self.healthy, stream_challenge=5))
        self.assertEqual(1, self.input.direction)
        self.now += 0.16
        self.assertEqual(0, self.input.poll(None, self.healthy))

    def test_press_challenge_cannot_cross_pages_or_replay_after_release(self):
        self.input.issue_press_challenge("page", 5, self.now)
        stamp = int(self.now * 1000)
        self.input.issue_press_challenge("other", 7, self.now)
        self.assertFalse(self.input.web("start", 1, "wrong-token", "page", stamp,
                                        self.healthy, stream_challenge=7))
        self.assertFalse(self.input.web("start", 1, "wrong-page", "other", stamp,
                                        self.healthy, stream_challenge=5))
        self.assertTrue(self.input.release_page("page"))
        self.assertTrue(self.input.stream_presence("page", self.now))
        self.assertFalse(self.input.web("start", 1, "old", "page", stamp,
                                        self.healthy, stream_challenge=5))

    def test_background_page_keeps_pedal_until_supervision_disconnects(self):
        arbiter = HoldInput(lambda: self.now, supervised_pedal=True)
        self.assertTrue(arbiter.stream_presence("page", self.now))
        arbiter.watch_pedal("page", self.now)
        arbiter.poll((False, False), self.healthy)
        self.assertEqual(1, arbiter.poll((True, False), self.healthy))
        self.assertTrue(arbiter.release_page("page"))
        for _ in range(5):
            self.now += 0.1
            arbiter.watch_pedal("page", self.now)
            self.assertEqual(1, arbiter.poll((True, False), self.healthy))
        arbiter.close_pedal_watch("page")
        self.assertEqual(0, arbiter.direction)
        self.assertEqual("HOLD_PAGE_LINK_LOST", arbiter.stop_reason)
        self.assertTrue(arbiter.stream_presence("new", self.now))
        arbiter.watch_pedal("new", self.now)
        self.assertEqual(0, arbiter.poll((True, False), self.healthy))

    def test_new_pedal_press_waits_for_normal_handoff_but_not_for_fault_recovery(self):
        waiting = HoldFeedback(healthy=True, normal_handoff=True, reverse_available=True, stop_sequence=2)
        ready = HoldFeedback(healthy=True, ready=True, reverse_available=True, stop_sequence=2)
        self.input.poll((False, False), ready)
        self.assertEqual(0, self.input.poll((False, True), waiting))
        self.now += 0.12
        self.presence(2)
        self.assertEqual(-1, self.input.poll((False, True), ready))
        self.input.poll((False, False), ready)
        self.input.poll((False, True), waiting)
        self.input.poll((False, True), HoldFeedback())
        self.assertEqual(0, self.input.poll((False, True), ready))

    def test_quick_alternation_can_wait_for_prior_release_to_arrive_in_feedback(self):
        active = HoldFeedback(healthy=True, motion_active=True, reverse_available=True)
        done = HoldFeedback(healthy=True, ready=True, reverse_available=True, stop_sequence=1,
                            stop_reason="HOLD_RELEASED")
        self.input.poll((False, False), self.healthy)
        self.assertEqual(1, self.input.poll((True, False), self.healthy))
        self.input.poll((False, False), active, interrupted=True)
        self.assertEqual("HOLD_RELEASED", self.input.stop_reason)
        self.assertEqual(0, self.input.poll((False, True), active))
        self.assertEqual(-1, self.input.poll((False, True), done))

    def test_duplicate_same_direction_start_keeps_the_current_press(self):
        self.assertTrue(self.web("start"))
        self.assertTrue(self.web("start"))
        self.assertFalse(self.web("start", press_id="other"))
        self.assertEqual(1, self.input.direction)
        self.assertTrue(self.web("keepalive"))


class WorkstationInputApiTest(unittest.IsolatedAsyncioTestCase):
    async def test_socket_echo_grants_control_and_disconnect_releases_it(self):
        received = asyncio.Queue()
        sent = asyncio.Queue()

        async def receive():
            payload = await received.get()
            if payload is None:
                raise WebSocketDisconnect()
            return json.dumps(payload)

        socket = SimpleNamespace(query_params={"history": "0", "page_id": "page"},
                                 accept=AsyncMock(), receive_text=receive, send_json=sent.put)
        arbiter = HoldInput()
        with patch.object(app, "hold_input", arbiter), patch.object(app.bridge, "publish_hold") as publish:
            task = asyncio.create_task(app.websocket_state(socket))
            try:
                first = (await asyncio.wait_for(sent.get(), 1))["input_control"]
                self.assertEqual(0, first["epoch"])
                await received.put({"visible": True, "epoch": 1, "challenge": first["challenge"]})
                grant = (await asyncio.wait_for(sent.get(), 1))["input_control"]
                self.assertEqual(1, grant["epoch"])
                self.assertEqual("page", arbiter.active_page())
                self.assertTrue(arbiter.web("start", 1, "press", "page", 0,
                                           HoldFeedback(healthy=True, ready=True),
                                           stream_challenge=grant["challenge"]))
                original = arbiter.web_until
                with (patch.object(app.bridge, "hold_feedback", return_value=HoldFeedback(healthy=True)),
                      patch.object(app, "_power_motion_allowed", return_value=True)):
                    for press in ("wrong", "press"):
                        control = (await asyncio.wait_for(sent.get(), 1))["input_control"]
                        await received.put({"visible": True, "epoch": 1,
                                            "challenge": control["challenge"],
                                            "held": {"press_id": press, "direction": 1}})
                        await asyncio.sleep(0.015)
                        if press == "wrong":
                            self.assertEqual(original, arbiter.web_until)
                    self.assertGreater(arbiter.web_until, original)
            finally:
                await received.put(None)
                await asyncio.wait_for(task, 1)
            self.assertIsNone(arbiter.active_page())
            publish.assert_called_once_with(0, "HOLD_PAGE_LINK_LOST")

    async def test_unwritable_operation_log_does_not_replace_accepted_response(self):
        request = Request({"type": "http", "method": "POST", "path": "/api/traction/prepare",
                           "headers": []})
        accepted = Response(status_code=200)

        async def handler(_request):
            return accepted

        with (
            patch.object(app, "_write_operation", side_effect=PermissionError("read-only log")),
            self.assertLogs(app.logger, level="ERROR"),
        ):
            self.assertIs(accepted, await app.record_operation(request, handler))

    async def test_state_without_history_preserves_live_and_pedal_feedback(self):
        for mode in ("digits", "device"):
            with self.subTest(mode=mode), patch.object(app, "HOLD_INPUT_MODE", mode):
                compact = app._workstation_state(include_history=False)
                full = app._workstation_state()
                self.assertNotIn("history", compact)
                self.assertIn("history", full)
                for state in (compact, full):
                    self.assertEqual(mode, state["hold_input_mode"])
                    self.assertIn("fr5", state)
                    self.assertIn("traction", state)
                    self.assertEqual(mode == "device", "pedal_connected" in state)
