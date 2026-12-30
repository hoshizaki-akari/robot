#!/usr/bin/env python3
"""FastAPI application for the clean FR5 traction workstation."""

from __future__ import annotations

import asyncio
import csv
import io
import json
import logging
import math
import os
import signal
import tempfile
import threading
import time
import zipfile
from contextlib import asynccontextmanager, suppress
from pathlib import Path
from typing import Literal
from urllib.parse import unquote

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field
from starlette.background import BackgroundTask

try:
    from .backend.auto_recovery import TransientFaultRecovery
    from .backend.hold_input import INPUT_LEASE_S, HoldInput, LinuxFootPedal
    from .backend.ros_bridge import RosBridge, RosBridgeError
except ImportError:
    from backend.auto_recovery import TransientFaultRecovery
    from backend.hold_input import INPUT_LEASE_S, HoldInput, LinuxFootPedal
    from backend.ros_bridge import RosBridge, RosBridgeError


ROOT = Path(__file__).resolve().parent
STATIC = ROOT / "static"
SESSION_ROOT = (
    ROOT / Path(os.environ.get("FR5_TRACTION_DATA_DIR") or "debug/traction_sessions").expanduser()
).resolve()
OPERATIONS_PATH = SESSION_ROOT / "operations.csv"
OPERATION_LOCK = threading.Lock()
SETTINGS_PATH = Path(
    os.environ.get(
        "FR5_WORKSTATION_SETTINGS_PATH",
        Path.home() / ".local" / "state" / "fr5-traction" / "settings.json",
    )
).expanduser()
SETTINGS_LOCK = threading.Lock()
SETTINGS_UPDATE_LOCK = threading.Lock()
HOLD_THRESHOLD_DEFAULTS = {"hold_slack_force_n": 5.0, "hold_direction_lock_force_n": 8.0}
DEFAULT_SETTINGS = {"traction_force_limit_n": 100.0, "hold_speed_mm_s": 50.0, **HOLD_THRESHOLD_DEFAULTS}
bridge = RosBridge()
# The workstation chooses one input path for a key, never both.
HOLD_INPUT_MODE = os.environ.get("FR5_HOLD_INPUT_MODE", "digits")
if HOLD_INPUT_MODE not in {"device", "digits"}:
    raise ValueError("FR5_HOLD_INPUT_MODE must be device or digits")
hold_input = HoldInput(supervised_pedal=True)
logger = logging.getLogger(__name__)
POWER_LIFECYCLE = os.environ.get("FR5_WORKSTATION_POWER_LIFECYCLE") == "1"
_power_state = "waiting" if POWER_LIFECYCLE else "inactive"
_power_message = "等待确认机械臂使能" if POWER_LIFECYCLE else ""


def _set_power_state(state: str, message: str) -> None:
    global _power_state, _power_message
    _power_state, _power_message = state, message


def _power_motion_allowed() -> bool:
    return not POWER_LIFECYCLE or _power_state == "ready"


def _power_manager_stopped(snapshot: dict) -> bool:
    traction, fr5 = snapshot.get("traction", {}), snapshot.get("fr5", {})
    return (
        not snapshot.get("simulation") and snapshot.get("connected") is True
        and fr5.get("connected") is True and traction.get("connected") is True
        and all(type(part.get("data_age_ms")) is int and 0 <= part["data_age_ms"] <= 250
                for part in (fr5, traction))
        and traction.get("hold_to_move") is True and traction.get("calibrated") is True
        and traction.get("state") == 1 and traction.get("hold_direction") == 0
        and traction.get("ready") is True and not traction.get("fault_code")
    )


def _shutdown_load_error(snapshot: dict) -> str | None:
    """Check only communication and device health before a manual unload consent.

    The operator's explicit no-load confirmation is the load gate for the
    workstation power-off action. Pose-force compensation is a motion/force
    feedback feature and must not decide whether RobotEnable(0) is sent.
    """
    traction, fr5 = snapshot.get("traction", {}), snapshot.get("fr5", {})
    if snapshot.get("simulation") or snapshot.get("connected") is not True:
        return "机械臂或牵引状态未连接，本次关闭取消"
    for label, part in (("关节", fr5), ("牵引", traction)):
        age = part.get("data_age_ms")
        if part.get("connected") is not True or type(age) is not int or not 0 <= age <= 250:
            return f"{label}反馈不可用或过期({age}ms)，本次关闭取消"
    if traction.get("state") in (9, 10) or traction.get("fault_code"):
        return f"设备故障／急停({traction.get('fault_code') or traction.get('state')})，本次关闭取消"
    return None

async def _startup_workstation_power() -> None:
    # One evaluation after initial confirmed readiness; no retry after a
    # command has been sent, no fault resets, no automatic resumed movement.
    while _power_state == "waiting":
        snapshot = bridge.snapshot(include_history=False)
        if snapshot.get("traction", {}).get("state") in (9, 10):
            _set_power_state("blocked", "设备故障或急停，未自动上使能")
            return
        if _power_manager_stopped(snapshot):
            _set_power_state("starting", "正在确认机械臂使能")
            try:
                hold_input.stop()
                bridge.publish_hold(0)
                service = "workstation_power_on"
                while True:
                    try:
                        result = await asyncio.to_thread(bridge.call, service)
                        break
                    except RosBridgeError as pending:
                        if str(pending) != "POWER_ENABLE_PENDING":
                            raise
                    if _power_state not in ("starting", "confirming"):
                        return
                    _set_power_state("confirming", "等待控制柜确认上使能")
                    service = "workstation_power_status"
                    await asyncio.sleep(0.2)
                    if _power_state != "confirming":
                        return
                    if not _power_manager_stopped(bridge.snapshot(include_history=False)):
                        raise RosBridgeError("牵引状态或停稳反馈异常")
            except RosBridgeError as error:
                if _power_state not in ("starting", "confirming"):
                    return
                detail = str(error)
                if detail.startswith("POWER_NOT_SAFE:"):
                    _set_power_state("blocked", detail.removeprefix("POWER_NOT_SAFE:").strip())
                else:
                    _set_power_state("blocked", f"上使能未确认：{detail}")
            else:
                if _power_state in ("starting", "confirming"):
                    _set_power_state("ready", result["message"])
            return
        await asyncio.sleep(0.1)

OPERATION_NAMES = {
    "/api/traction/prepare": "重新校准",
    "/api/traction/target": "设置目标力",
    "/api/traction/mode": "切换工作模式",
    "/api/traction/enter-mode": "进入工作状态",
    "/api/traction/start": "开始牵引",
    "/api/traction/stop": "结束任务",
    "/api/traction/unload": "卸力",
    "/api/traction/emergency-stop": "急停",
    "/api/traction/emergency-recover": "急停恢复",
    "/api/traction/reset-fault": "故障复位",
    "/api/settings": "保存参数",
    "/api/settings/hold-speed": "设置加减力速度",
    "/api/system/shutdown": "关闭程序",
}


def _read_settings() -> dict[str, float]:
    with SETTINGS_LOCK:
        try:
            raw = json.loads(SETTINGS_PATH.read_text(encoding="utf-8"))
        except (FileNotFoundError, OSError, json.JSONDecodeError, TypeError):
            return dict(DEFAULT_SETTINGS)
    try:
        limit = float(raw.get("traction_force_limit_n", 100.0)) if isinstance(raw, dict) else 100.0
    except (TypeError, ValueError):
        limit = 100.0
    if not math.isfinite(limit):
        limit = 100.0
    try:
        speed = float(raw.get("hold_speed_mm_s", 50.0)) if isinstance(raw, dict) else 50.0
    except (TypeError, ValueError):
        speed = 50.0
    thresholds = dict(HOLD_THRESHOLD_DEFAULTS)
    if isinstance(raw, dict):
        try:
            slack, lock = (float(raw.get(name, default)) for name, default in thresholds.items())
            if 0.0 < slack < lock and math.isfinite(lock):
                thresholds.update(hold_slack_force_n=slack, hold_direction_lock_force_n=lock)
        except (TypeError, ValueError):
            pass
    return {"traction_force_limit_n": max(1.0, limit),
            "hold_speed_mm_s": speed if 1.0 <= speed <= 50.0 else 50.0, **thresholds}


def _write_settings(settings: dict[str, float]) -> None:
    with SETTINGS_LOCK:
        SETTINGS_PATH.parent.mkdir(parents=True, exist_ok=True)
        temporary = SETTINGS_PATH.with_suffix(".tmp")
        temporary.write_text(
            json.dumps(settings, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        os.replace(temporary, SETTINGS_PATH)


def _write_operation(
    action: str,
    operator: str,
    role: str,
    detail: str,
    http_status: int,
    snapshot: dict,
) -> None:
    traction = snapshot.get("traction", {})
    row = [
        f"{time.time():.6f}",
        action,
        operator or "--",
        role or "--",
        detail or "{}",
        "成功" if 200 <= http_status < 300 else "失败",
        http_status,
        traction.get("state_name", "UNKNOWN"),
        traction.get("target_force_n", ""),
        traction.get("actual_force_n", ""),
        traction.get("fault_code", ""),
        traction.get("stop_reason", ""),
    ]
    with OPERATION_LOCK:
        SESSION_ROOT.mkdir(parents=True, exist_ok=True)
        exists = OPERATIONS_PATH.exists()
        with OPERATIONS_PATH.open("a", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            if not exists:
                writer.writerow(
                    [
                        "timestamp",
                        "action",
                        "operator",
                        "role",
                        "detail",
                        "result",
                        "http_status",
                        "traction_state",
                        "target_force_n",
                        "actual_force_n",
                        "fault_code",
                        "stop_reason",
                    ]
                )
            writer.writerow(row)


def _read_operations() -> list[dict[str, str]]:
    with OPERATION_LOCK:
        if not OPERATIONS_PATH.exists():
            return []
        with OPERATIONS_PATH.open(newline="", encoding="utf-8") as stream:
            return list(csv.DictReader(stream))


def _stamp_value(value: dict | None) -> float:
    if not value:
        return 0.0
    return float(value.get("sec", 0)) + float(value.get("nanosec", 0)) * 1e-9


def _operations_in_session(summary: dict, operations: list[dict]) -> list[dict]:
    started = _stamp_value(summary.get("start_time"))
    ended = _stamp_value(summary.get("end_time"))
    return [
        row
        for row in operations
        # A stop request is written after the ROS service has returned, while
        # the manager finalizes the session just before that response. Keep a
        # small end tolerance so the operator's final click stays with the run.
        if started <= float(row.get("timestamp", 0.0)) <= ended + 2.0
    ]


def _apply_persisted_settings() -> None:
    with SETTINGS_UPDATE_LOCK:
        traction = bridge.snapshot().get("traction", {})
        if not traction.get("connected"):
            return
        settings = _read_settings()
        if traction.get("hold_to_move"):
            reported_speed = traction.get("hold_speed_mm_s")
            if any(traction.get(name) not in (None, settings[name]) for name in HOLD_THRESHOLD_DEFAULTS):
                bridge.set_hold_parameters({name: settings[name] for name in (*HOLD_THRESHOLD_DEFAULTS, "hold_speed_mm_s")})
            elif reported_speed is not None and reported_speed != settings["hold_speed_mm_s"]:
                bridge.set_hold_speed(settings["hold_speed_mm_s"])
        else:
            reported_limit = traction.get("target_force_max_n")
            if reported_limit is not None and reported_limit != settings["traction_force_limit_n"]:
                bridge.set_target_force_limit(settings["traction_force_limit_n"])


async def _sync_startup_settings() -> None:
    # A ROS manager can restart while the web server stays open. Compare its
    # fresh reported range with the persisted setting throughout this process;
    # matching states and disconnected managers receive no parameter writes.
    # This task only synchronizes a parameter and never performs calibration.
    while True:
        try:
            await asyncio.to_thread(_apply_persisted_settings)
        except RosBridgeError:
            pass
        await asyncio.sleep(2.0)


async def _recover_transient_faults() -> None:
    recovery = TransientFaultRecovery()
    while True:
        if _power_motion_allowed():
            await asyncio.to_thread(recovery.poll, bridge)
        await asyncio.sleep(0.5)


async def _poll_hold_input() -> None:
    pedal = (LinuxFootPedal(os.environ.get("FR5_FOOT_PEDAL_DEVICE"))
             if HOLD_INPUT_MODE == "device" else None)
    try:
        while True:
            pressed = pedal.read() if pedal is not None else None
            if not _power_motion_allowed():
                hold_input.stop()
                bridge.publish_hold(0)
                await asyncio.sleep(0.04)
                continue
            previous_direction = hold_input.direction
            feedback = bridge.hold_feedback()
            direction = hold_input.poll(
                pressed, feedback, interrupted=pedal.interrupted if pedal is not None else False,
            )
            bridge.publish_hold(direction, hold_input.stop_reason, resume_direction=hold_input.resume_direction)
            if previous_direction and not direction and hold_input.stop_reason == "HOLD_FEEDBACK_LOST":
                logger.warning("HOLD_FEEDBACK_LOST source=workstation %s", feedback.unhealthy_reason)
            await asyncio.sleep(0.04)
    finally:
        hold_input.stop()
        try:
            bridge.publish_hold(0)
        finally:
            if pedal is not None:
                pedal.close()


@asynccontextmanager
async def lifespan(_: FastAPI):
    settings = _read_settings()
    bridge.expect_hold_speed(settings["hold_speed_mm_s"])
    bridge.expect_hold_thresholds({name: settings[name] for name in HOLD_THRESHOLD_DEFAULTS})
    bridge.start()
    settings_sync = asyncio.create_task(_sync_startup_settings())
    auto_recovery = asyncio.create_task(_recover_transient_faults())
    pedal_input = asyncio.create_task(_poll_hold_input())
    power_startup = asyncio.create_task(_startup_workstation_power()) if POWER_LIFECYCLE else None
    try:
        yield
    finally:
        tasks = (settings_sync, auto_recovery, pedal_input) + ((power_startup,) if power_startup else ())
        for task in tasks:
            task.cancel()
        try:
            await asyncio.wait(tasks)
            for task in tasks:
                if not task.cancelled():
                    task.result()
        finally:
            bridge.stop()


app = FastAPI(title="FR5 Traction Workstation", lifespan=lifespan)
app.mount("/assets", StaticFiles(directory=STATIC), name="assets")


@app.middleware("http")
async def record_operation(request: Request, call_next):
    action = OPERATION_NAMES.get(request.url.path) if request.method == "POST" else None
    if not action or request.url.path == "/api/traction/heartbeat":
        return await call_next(request)
    status_code = 500
    try:
        response = await call_next(request)
        status_code = response.status_code
        return response
    finally:
        operator = unquote(request.headers.get("x-operator", "--"))
        role = unquote(request.headers.get("x-role", "--"))
        detail = unquote(request.headers.get("x-operation-detail", "{}"))
        try:
            await asyncio.to_thread(
                _write_operation, action, operator, role, detail, status_code,
                bridge.snapshot(include_history=False),
            )
        except OSError:
            logger.exception("无法写入操作记录：%s", action)


class TargetRequest(BaseModel):
    target_force_n: float = Field(ge=0.0, allow_inf_nan=False)


class SettingsRequest(BaseModel):
    traction_force_limit_n: float = Field(ge=1.0, allow_inf_nan=False)


class HoldSpeedSettingsRequest(BaseModel):
    hold_speed_mm_s: float = Field(ge=1.0, le=50.0, allow_inf_nan=False)
    hold_slack_force_n: float | None = Field(default=None, gt=0.0, allow_inf_nan=False)
    hold_direction_lock_force_n: float | None = Field(default=None, gt=0.0, allow_inf_nan=False)


class OperationModeRequest(BaseModel):
    mode: Literal[1, 2, 3]


class PedalPresenceRequest(BaseModel):
    page_id: str = Field(min_length=1, max_length=80)
    sequence: int = Field(ge=0)
    visible: bool
    sent_at_ms: int


class HoldRequest(BaseModel):
    action: Literal["start", "keepalive", "stop"]
    direction: Literal[-1, 0, 1]
    press_id: str = Field(min_length=1, max_length=80)
    page_id: str = Field(min_length=1, max_length=80)
    sent_at_ms: int
    stream_challenge: int | None = Field(default=None, ge=1)


def _workstation_state(*, include_history: bool = True) -> dict:
    snapshot = bridge.snapshot(include_history=include_history)
    snapshot["hold_input_mode"] = HOLD_INPUT_MODE
    if POWER_LIFECYCLE:
        snapshot["workstation_power_state"] = _power_state
        snapshot["workstation_power_message"] = _power_message
        if not _power_motion_allowed():
            snapshot["traction"]["ready"] = False
            snapshot["traction"]["message"] = _power_message
    if HOLD_INPUT_MODE == "device":
        snapshot["pedal_connected"] = hold_input.pedal_connected
    return snapshot


@app.get("/")
def index() -> FileResponse:
    return FileResponse(STATIC / "090105.html")


@app.get("/api/health")
def health() -> dict:
    snapshot = bridge.snapshot()
    return {
        "ok": snapshot["connected"],
        "fr5_connected": snapshot["fr5"]["connected"],
        "traction_connected": snapshot["traction"]["connected"],
        "state": snapshot["traction"].get("state_name", "INITIALIZING"),
    }


@app.get("/api/state")
def state() -> dict:
    return _workstation_state()


@app.get("/api/settings")
def get_settings() -> dict:
    return _read_settings()


@app.post("/api/settings")
def save_settings(request: SettingsRequest) -> dict:
    with SETTINGS_UPDATE_LOCK:
        settings = _read_settings()
        settings["traction_force_limit_n"] = request.traction_force_limit_n
        try:
            bridge.set_target_force_limit(settings["traction_force_limit_n"])
        except RosBridgeError as error:
            raise HTTPException(status_code=409, detail=str(error)) from error
        _write_settings(settings)
    return settings


@app.post("/api/settings/hold-speed")
def save_hold_speed(request: HoldSpeedSettingsRequest) -> dict:
    slack, lock = request.hold_slack_force_n, request.hold_direction_lock_force_n
    if (slack is not None or lock is not None) and (slack is None or lock is None or lock <= slack):
        raise HTTPException(status_code=422, detail="锁向阈值必须大于松绳阈值，请同时填写两项")
    with SETTINGS_UPDATE_LOCK:
        settings = _read_settings()
        speed = request.hold_speed_mm_s
        updates = {"hold_speed_mm_s": speed}
        if slack is not None and lock is not None:
            updates.update(hold_slack_force_n=slack, hold_direction_lock_force_n=lock)
        try:
            if len(updates) == 1:
                bridge.set_hold_speed(speed)
            else:
                bridge.set_hold_parameters(updates)
        except RosBridgeError as error:
            raise HTTPException(status_code=409, detail=str(error)) from error
        settings.update(updates)
        try:
            _write_settings(settings)
        except OSError as error:
            logger.exception("无法保存加减力参数")
            raise HTTPException(status_code=500, detail="参数未保存，正在恢复上次设置") from error
        bridge.expect_hold_speed(speed)
        bridge.expect_hold_thresholds({name: settings[name] for name in HOLD_THRESHOLD_DEFAULTS})
    return settings


@app.get("/api/traction/history")
def history() -> dict:
    result = bridge.snapshot()["history"]
    operations = _read_operations()
    for summary in result.get("summaries", []):
        session_operations = _operations_in_session(summary, operations)
        identified = next(
            (
                row
                for row in session_operations
                if row.get("operator") not in (None, "", "--")
            ),
            None,
        )
        summary["operator"] = identified.get("operator", "--") if identified else "--"
        summary["role"] = identified.get("role", "系统") if identified else "系统"
        summary["operation_count"] = len(session_operations)
    return result


def _call(name: str, target_force_n: float | None = None) -> dict:
    if name in ("start", "unload", "prepare", "set_target_force", "hardware_emergency_recover",
                "reset_fault") and not _power_motion_allowed():
        raise HTTPException(409, "机械臂使能尚未确认或关闭处理中，操作已禁止")
    try:
        return bridge.call(name, target_force_n)
    except RosBridgeError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error


def _terminate_workstation() -> None:
    """Stop the tablet supervisor, or just this web process when run manually."""
    time.sleep(0.5)
    raw_supervisor_pid = os.environ.get("FR5_WORKSTATION_SUPERVISOR_PID", "")
    supervisor_pid = int(raw_supervisor_pid) if raw_supervisor_pid.isdigit() else 0
    target_pid = supervisor_pid if supervisor_pid > 1 else os.getpid()
    os.kill(target_pid, signal.SIGTERM)


class ShutdownRequest(BaseModel):
    load_removed: bool = False


@app.post("/api/system/shutdown")
async def shutdown_program(request: ShutdownRequest) -> dict:
    if not POWER_LIFECYCLE:
        raise HTTPException(409, "当前不是正式工作站的使能生命周期，未关闭控制服务")
    if _power_state == "closed":
        return {"success": True, "message": "工作站正在关闭"}
    if _power_state in ("starting", "closing"):
        raise HTTPException(409, "使能操作处理中，请稍候")
    previous = "blocked" if _power_state == "confirming" else _power_state
    confirmed_at_ns = time.monotonic_ns()
    load_error = None

    def observe_load(snapshot):
        nonlocal load_error
        problem = _shutdown_load_error(snapshot)
        if problem and load_error is None:
            load_error = problem
            logger.warning("SHUTDOWN_REFUSED: %s", problem)

    observe_load(bridge.snapshot(include_history=False))
    _set_power_state("closing", "正在停止牵引并确认停稳，请保持绳带无载")
    hold_input.stop()
    bridge.publish_hold(0)
    # One confirmation starts one controlled stop and bounded shutdown.
    # Monitor while the stop service is still processing; any contradiction
    # invalidates this confirmation even if the reading later recovers.
    # Never substitute emergency stop or autonomous unloading.
    try:
        stop_task = asyncio.create_task(asyncio.to_thread(bridge.call, "stop"))
        while not stop_task.done():
            observe_load(bridge.snapshot(include_history=False))
            await asyncio.sleep(0.05)
        await stop_task
        deadline = time.monotonic() + 5.0
        while True:
            snapshot = bridge.snapshot(include_history=False)
            observe_load(snapshot)
            if _power_manager_stopped(snapshot):
                break
            if time.monotonic() > deadline:
                raise RosBridgeError("未收到健康、停稳的停止反馈，请检查设备后重试")
            await asyncio.sleep(0.05)
        if not request.load_removed:
            raise RosBridgeError("已停止牵引；未收到操作者实体无载确认，本次关闭取消")
        if load_error:
            raise RosBridgeError(load_error)
    except RosBridgeError as error:
        _set_power_state(previous if previous != "waiting" else "blocked", str(error))
        raise HTTPException(409, str(error)) from error
    try:
        result = await asyncio.to_thread(
            bridge.call, "workstation_power_off", confirmed_at_ns=confirmed_at_ns,
        )
    except RosBridgeError as error:
        detail = str(error)
        if detail.startswith("POWER_NOT_SAFE:"):
            logger.warning("SHUTDOWN_REFUSED: %s", detail)
            detail = detail.removeprefix("POWER_NOT_SAFE:").strip()
            _set_power_state(previous, detail)
        else:
            # Lost reply may mean the command executed; keep input locked.
            _set_power_state("blocked", f"下使能未确认：{detail}")
        raise HTTPException(409, detail) from error
    _set_power_state("closed", result["message"])
    threading.Thread(target=_terminate_workstation, daemon=True).start()
    return {"success": True, "message": "机械臂已确认下使能，工作站正在关闭"}


@app.post("/api/traction/prepare")
def prepare() -> dict:
    return _call("prepare")


@app.post("/api/traction/pedal-presence")
async def pedal_presence(request: PedalPresenceRequest) -> dict:
    accepted = hold_input.presence(
        request.page_id, request.sequence, request.visible, request.sent_at_ms,
    )
    if hold_input.direction == 0:
        bridge.publish_hold(0, hold_input.stop_reason)
    return {"success": accepted}


@app.post("/api/traction/hold")
async def hold(request: HoldRequest) -> dict:
    if request.action != "stop" and not _power_motion_allowed():
        raise HTTPException(409, "正在确认使能或关闭，禁止开始移动")
    if (request.direction == 0) != (request.action == "stop"):
        raise HTTPException(422, "松开指令方向应为 0，按住指令方向应为正向或反向")
    feedback = bridge.hold_feedback()
    accepted = hold_input.web(
        request.action, request.direction, request.press_id, request.page_id,
        request.sent_at_ms, feedback, stream_challenge=request.stream_challenge,
    )
    if hold_input.direction == 0:
        bridge.publish_hold(0, hold_input.stop_reason)
    if not accepted:
        if request.action == "keepalive":
            return {"success": True, "holding": hold_input.owns_web_press(
                request.page_id, request.press_id, request.direction,
            )}
        if hold_input.active_page() != request.page_id:
            message = "页面控制连接已变化，请松开后重新按住"
        elif request.direction < 0 and not feedback.reverse_available:
            message = "没有可用的减力方向，请先用加力确认方向"
        elif hold_input.pedal is not None and any(hold_input.pedal):
            message = "请先松开踏板，再使用网页按钮"
        elif not feedback.healthy:
            message = "机械臂反馈未就绪，无法开始移动"
        elif not feedback.ready:
            message = "机械臂尚未就绪，当前加减力未开始"
        else:
            message = "本次按压已失效，未开始移动"
        raise HTTPException(409, message)
    return {"success": True}


@app.post("/api/traction/target")
def set_target(request: TargetRequest) -> dict:
    configured_limit = _read_settings()["traction_force_limit_n"]
    if request.target_force_n > configured_limit:
        raise HTTPException(
            status_code=409,
            detail=f"目标牵引力不能超过当前设定上限 {configured_limit:g} N",
        )
    return _call("set_target_force", request.target_force_n)


@app.post("/api/traction/mode")
def set_operation_mode(request: OperationModeRequest) -> dict:
    if not _power_motion_allowed():
        raise HTTPException(409, "机械臂使能尚未确认或关闭处理中，操作已禁止")
    try:
        return bridge.set_operation_mode(request.mode)
    except RosBridgeError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error


@app.post("/api/traction/enter-mode")
def enter_operation_mode(request: OperationModeRequest) -> dict:
    if not _power_motion_allowed():
        raise HTTPException(409, "机械臂使能尚未确认或关闭处理中，操作已禁止")
    try:
        return bridge.enter_operation_mode(request.mode)
    except RosBridgeError as error:
        raise HTTPException(status_code=409, detail=str(error)) from error


@app.post("/api/traction/start")
def start() -> dict:
    return _call("start")


@app.post("/api/traction/stop")
def stop() -> dict:
    return _call("stop")


@app.post("/api/traction/unload")
def unload() -> dict:
    return _call("unload")


@app.post("/api/traction/emergency-stop")
def emergency_stop() -> dict:
    # Stop the FR5 at the hardware SDK layer first, then latch the traction
    # state machine. A successful response therefore confirms RobotEnable(0),
    # not merely a browser-side or ROS-state change.
    _call("hardware_emergency_stop")
    return _call("emergency_stop")


@app.post("/api/traction/emergency-recover")
def emergency_recover() -> dict:
    # Hardware recovery ends in enabled manual mode. The manager's health
    # subscription may receive that confirmation a moment after the hardware
    # service returns; retry only this transient readiness rejection.
    _call("hardware_emergency_recover")
    for attempt in range(20):
        try:
            return _call("reset_fault")
        except HTTPException as error:
            detail = str(error.detail)
            if not (
                "Reset rejected: FR5 must be stationary" in detail
                or "Reset rejected: FR5 must be enabled, stationary" in detail
            ):
                raise
            if attempt == 19:
                raise HTTPException(
                    status_code=409,
                    detail="机械臂已尝试恢复手动模式，但牵引系统仍未就绪；请检查设备状态后重试。",
                ) from error
            time.sleep(0.15)
    raise AssertionError("unreachable")


@app.post("/api/traction/reset-fault")
def reset_fault() -> dict:
    return _call("reset_fault")


@app.post("/api/traction/heartbeat")
def heartbeat(snapshot: bool = False) -> dict:
    bridge.heartbeat()
    # The page discards the response and receives live state via WebSocket.
    # Never deep-copy historical session records on this periodic liveness call.
    return ({"success": True, "snapshot": bridge.snapshot(include_history=False)}
            if snapshot else {"success": True})


@app.get("/api/traction/export/latest")
def export_latest() -> Response:
    summaries = history().get("summaries", [])
    output = io.StringIO()
    writer = csv.writer(output)
    writer.writerow(
        ["session_id", "operation_mode", "start_time", "end_time", "operator", "role", "operation_count", "target_force_n", "average_force_n", "max_force_n", "final_state", "stop_reason", "record_path"]
    )
    for item in summaries:
        writer.writerow(
            [
                item.get("session_id", ""),
                item.get("operation_mode", 0),
                item.get("start_time", ""),
                item.get("end_time", ""),
                item.get("operator", ""),
                item.get("role", ""),
                item.get("operation_count", ""),
                item.get("target_force_n", ""),
                item.get("average_force_n", ""),
                item.get("max_force_n", ""),
                item.get("final_state", ""),
                item.get("stop_reason", ""),
                item.get("record_path", ""),
            ]
        )
    return Response(
        content="\ufeff" + output.getvalue(),
        media_type="text/csv; charset=utf-8",
        headers={"Content-Disposition": "attachment; filename=traction_history.csv"},
    )


@app.get("/api/traction/export/session/{session_id}")
def export_session(session_id: str) -> FileResponse:
    if not session_id.startswith("session_") or not session_id[8:].isdigit():
        raise HTTPException(status_code=400, detail="记录编号无效")
    summaries = history().get("summaries", [])
    summary = next(
        (item for item in summaries if item.get("session_id") == session_id), None
    )
    if summary is None:
        raise HTTPException(status_code=404, detail="没有找到这条牵引记录")
    raw_record_path = Path(str(summary.get("record_path", "")))
    record_path = (
        raw_record_path.resolve()
        if raw_record_path.is_absolute()
        else (ROOT / raw_record_path).resolve()
    )
    try:
        record_path.relative_to(SESSION_ROOT)
    except ValueError as error:
        raise HTTPException(status_code=400, detail="记录文件路径无效") from error
    if not record_path.is_file():
        raise HTTPException(status_code=404, detail="详细牵引数据不存在")

    operations = _operations_in_session(summary, _read_operations())
    operation_output = io.StringIO()
    operation_fields = [
        "timestamp",
        "action",
        "operator",
        "role",
        "detail",
        "result",
        "http_status",
        "traction_state",
        "target_force_n",
        "actual_force_n",
        "fault_code",
        "stop_reason",
    ]
    operation_writer = csv.DictWriter(operation_output, fieldnames=operation_fields)
    operation_writer.writeheader()
    for row in operations:
        operation_writer.writerow({field: row.get(field, "") for field in operation_fields})

    export_directory = ROOT / "debug" / "traction_exports"
    export_directory.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        prefix=f"{session_id}_", suffix=".zip", dir=export_directory, delete=False
    ) as temporary:
        temporary_path = Path(temporary.name)
    with zipfile.ZipFile(
        temporary_path, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6
    ) as archive:
        archive.write(record_path, "traction.csv")
        archive.writestr(
            "summary.json", json.dumps(summary, ensure_ascii=False, indent=2)
        )
        archive.writestr("operations.csv", "\ufeff" + operation_output.getvalue())
        archive.writestr(
            "README.txt",
            "traction.csv：从初始校准到结束的完整时序数据，包含目标力、总张力、"
            "Fx/Fy/Fz、原始/滤波/锁定方向、方向状态、末端位置、速度和停止原因。\n"
            "operations.csv：该次记录时间范围内的页面操作、操作者、角色和执行结果。\n"
            "summary.json：本次牵引的开始/结束时间、目标力、平均力、最大力和最终状态。\n",
        )
    return FileResponse(
        temporary_path,
        media_type="application/zip",
        filename=f"{session_id}_full_log.zip",
        background=BackgroundTask(lambda: temporary_path.unlink(missing_ok=True)),
    )


@app.websocket("/ws")
async def websocket_state(websocket: WebSocket) -> None:
    await websocket.accept()
    include_history = websocket.query_params.get("history") != "0"
    page_id = websocket.query_params.get("page_id", "")
    if not 0 < len(page_id) <= 80:
        try:
            while True:
                await websocket.send_json(_workstation_state(include_history=include_history))
                await asyncio.sleep(0.1)
        except WebSocketDisconnect:
            return

    # Echo a recent server challenge on this connection. Delayed replies
    # expire against the original monotonic send time, without browser clocks.
    sent: dict[int, float] = {}
    challenge = 0
    epoch = 0
    next_state = 0.0
    incoming = asyncio.create_task(websocket.receive_text())
    try:
        while True:
            now = time.monotonic()
            if now >= next_state:
                state = _workstation_state(include_history=include_history)
                challenge += 1
                sent = {key: stamp for key, stamp in sent.items() if now - stamp < INPUT_LEASE_S}
                sent[challenge] = now
                active = hold_input.active_page()
                hold_input.issue_press_challenge(page_id, challenge, now)
                state["input_control"] = {
                    "challenge": challenge,
                    "epoch": epoch if active == page_id else 0,
                    "busy": active is not None and active != page_id,
                }
                await websocket.send_json(state)
                next_state = now + 0.1
            done, _ = await asyncio.wait({incoming}, timeout=max(0, next_state - time.monotonic()))
            if not done:
                continue
            payload = incoming.result()
            incoming = asyncio.create_task(websocket.receive_text())
            try:
                message = json.loads(payload)
            except ValueError:
                continue
            if not isinstance(message, dict) or type(message.get("epoch")) is not int:
                continue
            if message["epoch"] < epoch:
                continue
            if message.get("visible") is False:
                epoch = message["epoch"]
                if hold_input.release_page(page_id) and hold_input.direction == 0:
                    bridge.publish_hold(0, hold_input.stop_reason)
            elif type(message.get("challenge")) is int:
                timestamp = sent.pop(message["challenge"], None)
                if timestamp is not None:
                    if message.get("visible") is True and hold_input.stream_presence(page_id, timestamp):
                        epoch = message["epoch"]
                        # Explicit same-press renewal only. A presence echo alone
                        # must never keep motion alive or start a new press.
                        held = message.get("held")
                        if (isinstance(held, dict) and _power_motion_allowed()
                                and type(held.get("direction")) is int
                                and held["direction"] in (-1, 1)
                                and isinstance(held.get("press_id"), str)
                                and hold_input.owns_web_press(
                                    page_id, held["press_id"], held["direction"])):
                            hold_input.web(
                                "keepalive", held["direction"], held["press_id"], page_id,
                                0, bridge.hold_feedback(), stream_challenge=message["challenge"],
                            )
                            if hold_input.direction == 0:
                                bridge.publish_hold(0, hold_input.stop_reason)
                    if message.get("watch_pedal") is True:
                        hold_input.watch_pedal(page_id, timestamp)
    except WebSocketDisconnect:
        return
    finally:
        incoming.cancel()
        had_input = hold_input.direction != 0
        released = hold_input.release_page(page_id)
        hold_input.close_pedal_watch(page_id)
        if (released or had_input) and hold_input.direction == 0:
            bridge.publish_hold(0, hold_input.stop_reason)
        with suppress(asyncio.CancelledError, WebSocketDisconnect):
            await incoming
