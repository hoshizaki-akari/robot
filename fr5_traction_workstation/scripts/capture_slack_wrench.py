#!/usr/bin/env python3
"""Collect synchronized, stationary FR5 wrench and pose samples from ROS."""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
from collections import OrderedDict, deque
from datetime import datetime
from pathlib import Path
from statistics import median, stdev
from typing import NamedTuple

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, HTMLResponse
from pydantic import BaseModel, Field

ROOT = Path(__file__).resolve().parents[1]
MAX_GAP_S = 0.15
WINDOW_S = 1.0
SETTLE_S = 0.25
MIN_SAMPLES = 25
TOPICS = {
    "controller_wrench": "/controller_manager/wrench",
    "corrected_wrench": "/traction/corrected_wrench",
    "pose": "/controller_manager/ee_state",
    "joints": "/joint_states",
}
REQUIRED = {"controller_wrench", "pose", "joints"}


class Frame(NamedTuple):
    stamp_ns: int
    received_at: float
    position_m: tuple
    orientation_xyzw: tuple
    joint_rad: tuple
    joint_velocity_rad_s: tuple
    tcp_velocity: tuple
    controller_wrench: tuple


def xyz(message):
    return (message.x, message.y, message.z)


def wrench_values(message):
    return (*xyz(message.wrench.force), *xyz(message.wrench.torque))


def pose_values(message):
    q = message.pose.orientation
    return (*xyz(message.pose.position), q.x, q.y, q.z, q.w,
            *xyz(message.twist.linear), *xyz(message.twist.angular))


def stable_pose(frames):
    origin = frames[0]
    for frame in frames[1:]:
        if math.dist(frame.position_m, origin.position_m) > 0.001:
            return False
        dot = abs(sum(a * b for a, b in zip(origin.orientation_xyzw, frame.orientation_xyzw)))
        if dot < math.cos(math.radians(0.5) / 2):
            return False
    return True


class Collector:
    def __init__(self, output):
        self.output = output
        self.condition = threading.Condition()
        self.capture_lock = threading.Lock()
        self.pending = OrderedDict()
        self.still = deque(maxlen=480)
        self.last_frame = 0.0
        self.last_stamp = 0
        self.healthy_at = 0.0
        self.teaching = None
        self.poses = []

    def health(self, ok):
        with self.condition:
            self.healthy_at = time.monotonic() if ok else 0.0
            if not ok:
                self.still.clear()
            self.condition.notify_all()

    def teach(self, active):
        with self.condition:
            self.teaching = active
            if active:
                self.still.clear()
            self.condition.notify_all()

    def feed(self, part, message, values):
        if part != "joints" and message.header.frame_id != "base_link":
            return
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if abs(time.time_ns() - stamp_ns) > 250_000_000:
            return
        with self.condition:
            if not all(map(math.isfinite, values)):
                self.still.clear()
                return
            item = self.pending.setdefault(stamp_ns, {})
            item[part] = values
            if len(self.pending) > 600:
                self.pending.popitem(last=False)
            if stamp_ns <= self.last_stamp or not REQUIRED <= item.keys():
                return
            self.last_stamp = stamp_ns
            now = time.monotonic()
            pose = item["pose"]
            q_norm = math.hypot(*pose[3:7])
            joints = item["joints"]
            still = (abs(q_norm - 1) <= 0.02 and len(joints) == 12
                     and math.hypot(*joints[6:]) <= 0.02
                     and math.hypot(*pose[7:10]) <= 0.002
                     and math.hypot(*pose[10:13]) <= 0.02)
            if (not still or self.teaching is not False or now - self.healthy_at > 0.35
                    or now - self.last_frame > MAX_GAP_S
                    or (self.still and stamp_ns - self.still[-1].stamp_ns > MAX_GAP_S * 1e9)):
                self.still.clear()
            self.last_frame = now
            if still and self.teaching is False and now - self.healthy_at <= 0.35:
                self.still.append(Frame(stamp_ns, now, pose[:3], tuple(v / q_norm for v in pose[3:7]),
                                        joints[:6], joints[6:], pose[7:], item["controller_wrench"]))
            self.condition.notify_all()

    def status(self):
        with self.condition:
            fresh = time.monotonic() - self.last_frame <= MAX_GAP_S
            if not fresh:
                message = "等待机械臂位姿和测力反馈"
            elif time.monotonic() - self.healthy_at > 0.35:
                message = "驱动健康反馈未就绪"
            elif self.teaching is not False or not self.still:
                message = "请结束拖拽、松手并停稳"
            else:
                message = "已收到反馈，可以记录静止位姿"
            return {"message": message, "poses": list(self.poses)}

    def collect(self, note):
        clicked = time.monotonic()
        with self.condition:
            while time.monotonic() < clicked + 5.0:
                now = time.monotonic()
                if (self.still and self.teaching is False and now - self.healthy_at <= 0.35
                        and now - self.last_frame <= MAX_GAP_S):
                    start = max(clicked, self.still[0].received_at + SETTLE_S)
                    frames = [frame for frame in self.still if frame.received_at >= start]
                    if (len(frames) >= MIN_SAMPLES
                            and frames[-1].stamp_ns - frames[0].stamp_ns >= WINDOW_S * 1e9
                            and stable_pose(frames)):
                        rows = []
                        for frame in frames:
                            row = frame._asdict()
                            row.pop("received_at")
                            row["corrected_wrench"] = self.pending.get(frame.stamp_ns, {}).get("corrected_wrench")
                            rows.append(row)
                        break
                self.condition.wait(timeout=0.10)
            else:
                raise HTTPException(409, "未收到连续稳定的采样。请确认已松手停稳、反馈正常，然后再试。")

        pose = {
            "index": len(self.poses) + 1,
            "saved_at": datetime.now().astimezone().isoformat(),
            "note": note.strip(),
            "sample_count": len(rows),
            "position_m": [median(values) for values in zip(*(f.position_m for f in frames))],
            "orientation_xyzw": frames[len(frames) // 2].orientation_xyzw,
            "controller_wrench_median": [median(values) for values in zip(*(f.controller_wrench for f in frames))],
            "controller_wrench_stdev": [stdev(values) for values in zip(*(f.controller_wrench for f in frames))],
            "samples": rows,
        }
        entries = [*self.poses, pose]
        result = {
            "schema_version": 1,
            "load_condition": "slack_confirmed_by_operator",
            "pose_frame": "base_link",
            "wrench_order_and_units": ["Fx_N", "Fy_N", "Fz_N", "Tx_Nm", "Ty_Nm", "Tz_Nm"],
            "tcp_velocity_order_and_units": ["vx_m_s", "vy_m_s", "vz_m_s", "wx_rad_s", "wy_rad_s", "wz_rad_s"],
            "sources": TOPICS,
            "controller_wrench_description": "FR5 ft_sensor_data before workstation software zero",
            "raw_sensor_wrench_available": False,
            "poses": entries,
        }
        self.output.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.output.with_suffix(".json.tmp")
        temporary.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        temporary.replace(self.output)
        with self.condition:
            self.poses = entries
        return pose["index"]


PAGE = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>FR5 松绳位姿采集</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#edf2f7;color:#183049;font:16px system-ui,sans-serif}
main{max-width:780px;margin:48px auto;background:white;padding:clamp(20px,4vw,40px);border-radius:16px}
h1{margin-top:0}p{line-height:1.65}label,input{display:block}input{width:100%;margin:8px 0 16px;padding:10px}
button,a{display:inline-block;border:0;border-radius:8px;padding:12px 16px;margin:0 8px 8px 0;font:inherit}
button{background:#155fa2;color:white;cursor:pointer}button:disabled{opacity:.48}
a{background:#eaf1fa;color:#174970;text-decoration:none}a[hidden]{display:none}li{margin:9px 0}
#notice{min-height:1.65em;color:#154e7c}
</style>
<main><h1>FR5 松绳位姿采集</h1>
<p>保持绳带松弛。手动拖到目标位姿，松手后点击记录。每个点采集约 1 秒的稳定反馈，成功后自动保存。</p>
<p id="status" role="status">正在连接采集器</p>
<form id="capture"><label for="note">位姿备注（可选）</label>
<input id="note" maxlength="120" placeholder="例如：参考位、同位置换朝向、同朝向换位置">
<button id="record" type="submit">记录当前位姿</button>
<a id="download" href="/download" download hidden>下载全部数据</a></form>
<p id="notice" role="status"></p><h2 id="count">已记录 0 个位姿</h2><ol id="poses"></ol></main>
<script>
const el=id=>document.getElementById(id);
async function refresh(){
  try{
    const response=await fetch('/status',{cache:'no-store'});
    if(!response.ok)throw Error();
    const state=await response.json();
    el('status').textContent=state.message;
    el('download').hidden=state.poses.length===0;
    el('count').textContent='已记录 '+state.poses.length+' 个位姿';
    el('poses').replaceChildren(...state.poses.map(pose=>{
      const item=document.createElement('li');
      const xyz=pose.position_m.map(value=>(value*1000).toFixed(1)).join(', ');
      item.textContent=(pose.note || '位姿 '+pose.index)+' · '+xyz+' mm · '+pose.sample_count+' 条样本';
      return item;
    }));
  }catch(_){el('status').textContent='采集页面连接中断';}
}
el('capture').addEventListener('submit',async event=>{
  event.preventDefault();
  el('record').disabled=true;
  el('notice').textContent='正在等待稳定反馈并采集…';
  try{
    const response=await fetch('/record',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify({note:el('note').value})});
    const result=await response.json();
    if(!response.ok)throw Error(result.detail);
    el('notice').textContent='已保存位姿 '+result.index;
    el('note').value='';
    await refresh();
  }catch(error){el('notice').textContent=error.message || '采集失败';}
  finally{el('record').disabled=false;}
});
refresh();setInterval(refresh,700);
</script></html>"""


class RecordRequest(BaseModel):
    note: str = Field(default="", max_length=120)


def web_app(collector):
    app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)

    @app.get("/", response_class=HTMLResponse)
    def index():
        return PAGE

    @app.get("/status")
    def status():
        state = collector.status()
        state["poses"] = [{key: pose[key] for key in ("index", "note", "position_m", "sample_count")}
                          for pose in state["poses"]]
        return state

    @app.post("/record")
    def record(request: RecordRequest):
        if not collector.capture_lock.acquire(blocking=False):
            raise HTTPException(409, "已有一个点正在采集")
        try:
            return {"index": collector.collect(request.note)}
        except OSError as error:
            raise HTTPException(500, f"无法保存采集文件：{error.strerror}") from error
        finally:
            collector.capture_lock.release()

    @app.get("/download")
    def download():
        if not collector.output.is_file():
            raise HTTPException(404, "还没有已保存的位姿")
        return FileResponse(collector.output, filename=collector.output.name, media_type="application/json")

    return app


def main():
    import rclpy
    import uvicorn
    from fairino_msgs.msg import PoseTwist
    from geometry_msgs.msg import WrenchStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8083)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    stamp = datetime.now().astimezone()
    output = (args.output or ROOT / "debug/environment_checks" / stamp.strftime("%Y%m%d")
              / stamp.strftime("fr5_slack_wrench_%H%M%S_%f.json")).resolve()
    if output.exists():
        parser.error(f"输出文件已存在：{output}")
    collector = Collector(output)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("fr5_slack_wrench_capture")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    for part, kind, values in (
        ("controller_wrench", WrenchStamped, wrench_values),
        ("corrected_wrench", WrenchStamped, wrench_values),
        ("pose", PoseTwist, pose_values),
        ("joints", JointState, lambda msg: (*msg.position, *msg.velocity)
         if len(msg.position) == len(msg.velocity) == 6 else ()),
    ):
        node.create_subscription(kind, TOPICS[part],
                                 lambda msg, p=part, read=values: collector.feed(p, msg, read(msg)), 10)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Bool, "/controller_manager/healthy", lambda msg: collector.health(msg.data), qos)
    node.create_subscription(Bool, "/controller_manager/physical_teach_drag_active",
                             lambda msg: collector.teach(msg.data), qos)
    reader = threading.Thread(target=executor.spin)
    reader.start()
    print(f"采集页面 http://127.0.0.1:{args.port}/\n数据将保存到 {output}", flush=True)
    try:
        uvicorn.run(web_app(collector), host="127.0.0.1", port=args.port, access_log=False)
    finally:
        executor.shutdown()
        reader.join()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
