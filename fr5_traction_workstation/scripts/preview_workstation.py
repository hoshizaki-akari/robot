"""Run the workstation page against an isolated, in-memory exercise."""

import argparse
import asyncio
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Literal

import uvicorn
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

STATIC = Path(__file__).resolve().parents[1] / "static"
READY, SEARCHING, MOVING = 1, 3, 6
PRESS_TIMEOUT_S = 0.25

PREVIEW_TOOLS = """
<style>
  #previewTools {
    position: fixed; top: 124px; left: 24px; z-index: 10; padding: 8px 10px;
    display: flex; flex-wrap: wrap; align-items: center; gap: 6px; max-width: 254px;
    background: #fff4d6; color: #653a09; border: 1px solid #b45309; border-radius: 8px;
    font-size: 13px; box-shadow: 0 2px 8px #0003;
  }
  #previewTools strong { flex: 0 0 100%; }
  #previewTools button {
    padding: 4px 8px; background: #fff; color: inherit; border: 1px solid #b88950;
    border-radius: 5px; cursor: pointer;
  }
</style>
<aside id="previewTools" aria-label="离线演练">
  <strong>离线模拟 · 无真实机械臂</strong>
  <span>按住 1 加力，按住 2 减力，松开停止</span>
  <span>最近按键信号：<b id="digitEvent">等待按键</b></span>
  <button type="button" data-preview-action="load">模拟 12 N 张力</button>
  <button type="button" data-preview-action="reset">重置演练</button>
  <span>模拟位移 <span id="previewTravel">0.0</span> mm</span>
</aside>
<script>
  document.querySelectorAll('#previewTools button').forEach(button => {
    button.addEventListener('click', async () => {
      const action = button.dataset.previewAction;
      const response = await fetch('/preview/' + action, {method: 'POST'});
      if (response.ok && action === 'reset') location.reload();
    });
  });
</script>
"""


@dataclass
class Exercise:
    position_mm: float = 0.0
    hold_speed_mm_s: float = 50.0
    hold_slack_force_n: float = 5.0
    hold_direction_lock_force_n: float = 8.0
    force: float = 0.0
    latest_direction: bool = False
    need_direction: bool = False
    hold_direction: int = 0
    hold_id: tuple[str, str] | None = None
    expires_at: float = 0.0
    search_until: float = 0.0
    retired: deque = field(default_factory=lambda: deque(maxlen=256))
    updated_at: float = field(default_factory=time.monotonic)

    def stop(self) -> None:
        if self.hold_id is not None:
            self.retired.append(self.hold_id)
        self.hold_direction = 0
        self.hold_id = None
        self.search_until = 0.0
        if self.force <= self.hold_slack_force_n:
            self.need_direction = True

    def update(self) -> None:
        now = time.monotonic()
        if self.hold_id is None:
            self.updated_at = now
            return
        elapsed = min(now, self.expires_at) - self.updated_at
        self.updated_at = now
        if elapsed <= 0:
            self.stop()
            return
        speed = 50.0 if self.search_until else self.hold_speed_mm_s
        self.position_mm += self.hold_direction * speed * elapsed
        if self.search_until:
            if now >= self.search_until:
                self.force = max(self.force, self.hold_direction_lock_force_n)
                self.search_until = 0.0
                self.latest_direction = True
                self.need_direction = False
        else:
            self.force = max(0.0, self.force + self.hold_direction * 6.0 * elapsed)
        if now >= self.expires_at:
            self.stop()

    def snapshot(self) -> dict:
        self.update()
        direction = self.latest_direction and not self.need_direction
        return {
            "simulation": True,
            "hold_input_mode": "digits",
            "connected": True,
            "timestamp_wall": time.time(),
            "simulation_position_mm": self.position_mm,
            "traction": {
                "state": SEARCHING if self.search_until else MOVING if self.hold_direction else READY,
                "operation_mode": 1,
                "calibrated": True,
                "ready": True,
                "actual_force_n": self.force,
                "direction_available": direction,
                "direction_locked": direction and self.hold_direction != 0,
                "locked_direction_base": [1, 0, 0] if direction else None,
                "hold_to_move": True,
                "hold_direction": self.hold_direction,
                "hold_reverse_available": True,
                "hold_rope_slack": self.force <= self.hold_slack_force_n,
                "data_age_ms": 0,
            },
        }


class HoldRequest(BaseModel):
    action: Literal["start", "keepalive", "stop"]
    direction: Literal[-1, 0, 1]
    press_id: str = Field(min_length=1, max_length=96)
    page_id: str = Field(min_length=1, max_length=96)
    sent_at_ms: int


app = FastAPI(title="FR5 离线演练", docs_url=None, redoc_url=None, openapi_url=None)
app.mount("/assets", StaticFiles(directory=STATIC), name="assets")
exercise = Exercise()


def check(condition: bool, message: str) -> None:
    if not condition:
        raise HTTPException(409, message)


@app.get("/", response_class=HTMLResponse)
async def page() -> str:
    html = (STATIC / "090105.html").read_text(encoding="utf-8")
    html = html.replace("<title>", "<title>离线模拟 · ", 1)
    return html.replace("</body>", PREVIEW_TOOLS + "</body>", 1)


@app.websocket("/ws")
async def feedback(socket: WebSocket) -> None:
    await socket.accept()
    try:
        while True:
            await socket.send_json(exercise.snapshot())
            await asyncio.sleep(0.05)
    except WebSocketDisconnect:
        return


@app.get("/api/traction/history")
async def history() -> dict:
    return {"summaries": []}


@app.post("/api/system/shutdown")
async def preview_shutdown() -> dict:
    exercise.stop()
    return {"success": True, "message": "离线演练已停止；无真实机械臂，未发送使能指令。"}


@app.get("/api/health")
async def health() -> dict:
    return {"simulation": True, "fr5_connected": False, "traction_connected": False}


class HoldSpeedSettingsRequest(BaseModel):
    hold_speed_mm_s: float = Field(ge=1.0, le=50.0, allow_inf_nan=False)
    hold_slack_force_n: float | None = Field(default=None, gt=0.0, allow_inf_nan=False)
    hold_direction_lock_force_n: float | None = Field(default=None, gt=0.0, allow_inf_nan=False)


@app.get("/api/settings")
async def settings() -> dict:
    return {
        "hold_speed_mm_s": exercise.hold_speed_mm_s,
        "hold_slack_force_n": exercise.hold_slack_force_n,
        "hold_direction_lock_force_n": exercise.hold_direction_lock_force_n,
    }


@app.post("/api/settings/hold-speed")
async def save_hold_speed(request: HoldSpeedSettingsRequest) -> dict:
    exercise.update()
    check(exercise.hold_id is None, "请先松开操作")
    slack, lock = request.hold_slack_force_n, request.hold_direction_lock_force_n
    if slack is not None or lock is not None:
        check(slack is not None and lock is not None and lock > slack, "锁向阈值必须大于松绳阈值")
        exercise.hold_slack_force_n, exercise.hold_direction_lock_force_n = slack, lock
    exercise.hold_speed_mm_s = request.hold_speed_mm_s
    return await settings()


@app.post("/api/traction/heartbeat")
async def heartbeat() -> dict:
    return {"success": True}


@app.post("/api/traction/hold")
async def hold(request: HoldRequest) -> dict:
    exercise.update()
    identifier = (request.page_id, request.press_id)
    if request.action == "stop":
        if exercise.hold_id == identifier:
            exercise.stop()
        else:
            exercise.retired.append(identifier)
        return {"success": True}

    age_ms = time.time_ns() // 1_000_000 - request.sent_at_ms
    check(-100 <= age_ms <= 350, "按住请求已过期，请松开后重新按住")
    if request.action == "keepalive":
        if exercise.hold_id != identifier or exercise.hold_direction != request.direction:
            return {"success": True, "holding": False}
    else:
        check(identifier not in exercise.retired, "本次按住已结束，请重新按住")
        check(exercise.hold_id is None and request.direction != 0, "正在执行另一个按住操作")
        exercise.hold_id = identifier
        exercise.hold_direction = request.direction
        if request.direction == 1:
            if (exercise.force < exercise.hold_direction_lock_force_n
                    and (not exercise.latest_direction or exercise.need_direction)):
                exercise.search_until = time.monotonic() + 1.4
            else:
                exercise.latest_direction = True
                exercise.need_direction = False
    exercise.expires_at = time.monotonic() + PRESS_TIMEOUT_S
    return {"success": True}


@app.post("/api/traction/prepare")
async def prepare() -> dict:
    exercise.update()
    check(exercise.hold_id is None, "请先松开操作")
    exercise.force = 0.0
    exercise.latest_direction = False
    exercise.need_direction = True
    return {"success": True}


@app.post("/preview/load")
async def load_tension() -> dict:
    exercise.stop()
    exercise.force = 12.0
    exercise.latest_direction = True
    exercise.need_direction = False
    return {"success": True}


@app.post("/preview/reset")
async def reset() -> dict:
    global exercise
    exercise.stop()
    exercise = Exercise(retired=exercise.retired)
    return {"success": True}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8082)
    args = parser.parse_args()
    if args.port == 8081:
        parser.error("8081 is reserved for the workstation. Use a separate preview port.")
    uvicorn.run(app, host="127.0.0.1", port=args.port, access_log=False)
