"""Offline FastAPI lifecycle contract. No real ROS or SDK startup is used."""
import asyncio
import copy
import importlib.util
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

import json

import app


class LocalResponse:
    def __init__(self, status, chunks):
        self.status_code, self.body = status, b"".join(chunks)

    def json(self):
        return json.loads(self.body)


class LocalClient:
    """Call the real ASGI route in process, with no sockets or lifespan."""
    def __init__(self, asgi):
        self.asgi = asgi

    async def post(self, path, json=None):
        import json as codec
        body = codec.dumps(json).encode() if json is not None else b""
        scope = {"type": "http", "asgi": {"version": "3.0"}, "http_version": "1.1",
                 "method": "POST", "scheme": "http", "path": path,
                 "raw_path": path.encode(), "root_path": "", "query_string": b"",
                 "headers": [(b"content-type", b"application/json")],
                 "client": ("127.0.0.1", 1234), "server": ("offline", 80)}
        used = False
        status = None
        chunks = []

        async def receive():
            nonlocal used
            if not used:
                used = True
                return {"type": "http.request", "body": body, "more_body": False}
            await asyncio.Event().wait()

        async def send(message):
            nonlocal status
            if message["type"] == "http.response.start":
                status = message["status"]
            elif message["type"] == "http.response.body":
                chunks.append(message.get("body", b""))

        await self.asgi(scope, receive, send)
        return LocalResponse(status, chunks)


def stopped():
    return {"connected": True,
            "fr5": {"connected": True, "data_age_ms": 10},
            "traction": {"connected": True, "data_age_ms": 10, "state": 1,
                         "ready": True, "calibrated": True, "hold_to_move": True,
                         "hold_direction": 0, "fault_code": ""}}


class Bridge:
    def __init__(self):
        self.frame = stopped()
        self.calls = []
        self.fail = {}
        self.off_wait = None
        self.stop_updates = False

    def expect_hold_speed(self, _speed):
        pass

    def expect_hold_thresholds(self, _values):
        pass

    def start(self):
        self.calls.append("fake_start")

    def stop(self):
        self.calls.append("fake_stop")

    def snapshot(self, **kwargs):
        return copy.deepcopy(self.frame)

    def publish_hold(self, direction, *args, **kwargs):
        assert direction == 0
        self.calls.append("zero")

    def call(self, name, *args):
        self.calls.append(name)
        if name == "stop" and self.stop_updates:
            self.frame = stopped()
        if name == "workstation_power_off" and self.off_wait:
            self.off_wait.wait(1)
        if name in self.fail:
            raise app.RosBridgeError(self.fail[name])
        return {"success": True, "message": "fake confirmed"}


class WebPower(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.bridge = Bridge()
        self.terminate = threading.Event()
        self.patchers = [
            patch.object(app, "bridge", self.bridge),
            patch.object(app, "POWER_LIFECYCLE", True),
            patch.object(app, "_write_operation", lambda *a: None),
            patch.object(app, "_terminate_workstation", self.terminate.set),
        ]
        for p in self.patchers:
            p.start()
            self.addCleanup(p.stop)
        app._set_power_state("ready", "fake")
        self.client = LocalClient(app.app)

    async def asyncTearDown(self):
        app._set_power_state("inactive", "")

    async def close(self, confirmed=True):
        return await self.client.post("/api/system/shutdown", json={"load_removed": confirmed})

    async def test_start_is_one_call(self):
        app._set_power_state("waiting", "")
        await app._startup_workstation_power()
        await app._startup_workstation_power()
        self.assertEqual(["zero", "workstation_power_on"], self.bridge.calls)
        self.assertEqual(app._power_state, "ready")

    async def test_start_fault_no_command(self):
        app._set_power_state("waiting", "")
        self.bridge.frame["traction"]["state"] = 9
        await app._startup_workstation_power()
        self.assertEqual(self.bridge.calls, [])
        self.assertEqual(app._power_state, "blocked")

    async def test_start_failure_blocks_without_retry(self):
        app._set_power_state("waiting", "")
        self.bridge.fail["workstation_power_on"] = "timeout"
        await app._startup_workstation_power()
        await app._startup_workstation_power()
        self.assertEqual(self.bridge.calls.count("workstation_power_on"), 1)
        self.assertEqual(app._power_state, "blocked")

    async def test_formal_lifespan_calls_startup_once_without_real_ros(self):
        async def idle():
            await asyncio.Event().wait()

        with patch.object(app, "_sync_startup_settings", idle), patch.object(
            app, "_recover_transient_faults", idle
        ), patch.object(app, "_poll_hold_input", idle):
            app._set_power_state("waiting", "")
            async with app.lifespan(app.app):
                for _ in range(100):
                    if app._power_state == "ready":
                        break
                    await asyncio.sleep(0.005)
                self.assertEqual(app._power_state, "ready")
            self.assertEqual(self.bridge.calls, ["fake_start", "zero", "workstation_power_on", "fake_stop"])

    async def test_active_close_must_stop_then_get_new_confirmation(self):
        self.bridge.frame["traction"].update(state=6, hold_direction=1, ready=False)
        self.bridge.stop_updates = True
        self.assertEqual((await self.close()).status_code, 409)
        self.assertEqual(self.bridge.calls, ["zero", "stop"])
        self.assertFalse(self.terminate.is_set())
        self.assertEqual((await self.close()).status_code, 200)
        self.assertEqual(self.bridge.calls.count("workstation_power_off"), 1)

    async def test_close_order_and_idempotency(self):
        self.assertEqual((await self.close()).status_code, 200)
        self.assertTrue(self.terminate.wait(0.2))
        self.assertEqual(self.bridge.calls, ["zero", "stop", "workstation_power_off"])
        self.assertEqual((await self.close()).status_code, 200)
        self.assertEqual(self.bridge.calls.count("workstation_power_off"), 1)

    async def test_close_without_confirmation_stops_but_does_not_disable(self):
        self.assertEqual((await self.close(False)).status_code, 409)
        self.assertEqual(self.bridge.calls, ["zero", "stop"])
        self.assertFalse(self.terminate.is_set())

    async def test_close_stop_failure(self):
        self.bridge.fail["stop"] = "stop failed"
        self.assertEqual((await self.close()).status_code, 409)
        self.assertNotIn("workstation_power_off", self.bridge.calls)
        self.assertFalse(self.terminate.is_set())

    async def test_loaded_rejection_keeps_workstation_open(self):
        self.bridge.fail["workstation_power_off"] = "POWER_NOT_SAFE: loaded"
        self.assertEqual((await self.close()).status_code, 409)
        self.assertEqual(app._power_state, "ready")
        self.assertFalse(self.terminate.is_set())
        self.bridge.fail.clear()
        self.assertEqual((await self.close()).status_code, 200)

    async def test_uncertain_disable_blocks_motion_and_does_not_terminate(self):
        self.bridge.fail["workstation_power_off"] = "timeout"
        self.assertEqual((await self.close()).status_code, 409)
        self.assertEqual(app._power_state, "blocked")
        self.assertFalse(self.terminate.is_set())
        self.assertEqual((await self.client.post("/api/traction/start")).status_code, 409)

    async def test_concurrent_close_single_request(self):
        self.bridge.off_wait = threading.Event()
        first = asyncio.create_task(self.close())
        for _ in range(100):
            if "workstation_power_off" in self.bridge.calls:
                break
            await asyncio.sleep(0.001)
        self.assertEqual((await self.close()).status_code, 409)
        self.bridge.off_wait.set()
        self.assertEqual((await first).status_code, 200)
        self.assertEqual(self.bridge.calls.count("workstation_power_off"), 1)

    async def test_diagnostic_no_power_calls(self):
        with patch.object(app, "POWER_LIFECYCLE", False):
            self.assertEqual((await self.close()).status_code, 409)
        self.assertEqual(self.bridge.calls, [])

    async def test_offline_preview_is_in_memory(self):
        path = Path(__file__).resolve().parents[1] / "scripts/preview_workstation.py"
        spec = importlib.util.spec_from_file_location("preview_test", path)
        preview = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(preview)
        response = await LocalClient(preview.app).post("/api/system/shutdown", json={"load_removed": True})
        self.assertEqual(response.status_code, 200)
        self.assertEqual(self.bridge.calls, [])
        self.assertIn("离线", response.json()["message"])
