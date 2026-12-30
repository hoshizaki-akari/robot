#!/usr/bin/env bash
set -eo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "$PROJECT_DIR/.." && pwd)"
cd "$PROJECT_DIR"
# BEGIN FR5 local pedal binding
# This machine-only file holds one literal evdev symlink, never shell code.
pedal_device_file="${XDG_CONFIG_HOME:-$HOME/.config}/fr5-traction/pedal-device"
if [[ ${FR5_HOLD_INPUT_MODE-digits} == device && ! -v FR5_FOOT_PEDAL_DEVICE && ( -e "$pedal_device_file" || -L "$pedal_device_file" ) ]]; then
  pedal_lines=()
  if ! mapfile -t pedal_lines < "$pedal_device_file" ||
     [[ ${#pedal_lines[@]} != 1 ]] ||
     [[ ! "${pedal_lines[0]}" =~ ^/dev/input/by-(id|path)/[A-Za-z0-9_.:+%=-]+-event-kbd$ ]]; then
    echo "踏板配置无效：$pedal_device_file。未启动工作站。" >&2
    exit 2
  fi
  # A missing/disconnected configured pedal must not fall back to another HID.
  export FR5_FOOT_PEDAL_DEVICE="${pedal_lines[0]}"
fi
# END FR5 local pedal binding

source /opt/ros/humble/setup.bash
ROS_WS="${FR5_ROS_WS:-$PROJECT_DIR/ros2_overlay}"
if [[ ! -f "$ROS_WS/install/setup.bash" ]]; then
  echo "FR5 ROS2 工作区不存在或尚未编译：$ROS_WS" >&2
  exit 2
fi
source "$ROS_WS/install/setup.bash"
# Only the official workspace opts in, never preview or alternate ROS workspaces.
if [[ "$(realpath "$ROS_WS")" == "$(realpath "$PROJECT_DIR/ros2_overlay")" && "${FR5_WORKSTATION_POWER_LIFECYCLE:-1}" == 1 ]]; then
  export FR5_WORKSTATION_POWER_LIFECYCLE=1
else
  export FR5_WORKSTATION_POWER_LIFECYCLE=0
fi
set -u
VENV_DIR="${FR5_VENV_DIR:-$WORKSPACE_ROOT/.venv}"
if [[ ! -f "$VENV_DIR/bin/activate" ]]; then
  echo "Python 环境不存在：$VENV_DIR" >&2
  echo "请先运行：bash $PROJECT_DIR/scripts/tablet_setup_env.sh" >&2
  exit 2
fi
source "$VENV_DIR/bin/activate"
WORKSTATION_PORT="${WORKSTATION_PORT:-8081}"

# Test the same IPv4 bind as Uvicorn before initializing the ROS bridge.
# The original listener can be an active workstation or an unrelated app.
if [[ ! "$WORKSTATION_PORT" =~ ^[0-9]{1,5}$ ]] ||
   (( 10#$WORKSTATION_PORT < 1 || 10#$WORKSTATION_PORT > 65535 )); then
  echo "WORKSTATION_PORT 须为 1 到 65535 之间的端口。" >&2
  exit 2
fi
WORKSTATION_PORT="$((10#$WORKSTATION_PORT))"

# Keep the per-port lock through exec so concurrent launches have one owner.
RUN_DIR="${XDG_RUNTIME_DIR:-/tmp}/fr5-traction-$UID"
mkdir -p -- "$RUN_DIR"
exec 8>"$RUN_DIR/web-$WORKSTATION_PORT.lock"
startup_owner=0
if flock -n 8; then
  startup_owner=1
fi

probe_status=0
python - "$WORKSTATION_PORT" "$startup_owner" <<'PY' || probe_status=$?
import errno
import http.client
import json
import socket
import sys
import time

port = int(sys.argv[1])
startup_owner = sys.argv[2] == "1"
if startup_owner:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind(("127.0.0.1", port))
        except OSError as error:
            if error.errno != errno.EADDRINUSE:
                print(f"无法监听网页端口 {port}：{error.strerror}", file=sys.stderr)
                sys.exit(4)
        else:
            sys.exit(0)

def is_workstation():
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=0.5)
    try:
        connection.request("GET", "/openapi.json")
        response = connection.getresponse()
        if response.status != 200:
            return False
        schema = json.loads(response.read(128 * 1024))
        return (
            schema["info"]["title"] == "FR5 Traction Workstation"
            and "/api/health" in schema["paths"]
        )
    except (OSError, http.client.HTTPException, ValueError, KeyError, TypeError):
        return False
    finally:
        connection.close()

deadline = time.monotonic() + (0 if startup_owner else 4)
while True:
    if is_workstation():
        print(f"工作站已在运行：http://127.0.0.1:{port}/")
        sys.exit(10)
    if time.monotonic() >= deadline:
        break
    time.sleep(0.15)
if startup_owner:
    print(f"网页端口 {port} 已被占用，未识别到 FR5 工作站。可用 ss -ltnp 'sport = :{port}' 查看监听者。", file=sys.stderr)
else:
    print(f"端口 {port} 的工作站启动尚未就绪，请查看原启动终端。", file=sys.stderr)
sys.exit(4)
PY
if [[ "$probe_status" -eq 10 ]]; then
  exit 0
fi
if [[ "$probe_status" -ne 0 ]]; then
  exit "$probe_status"
fi

# One process owns the physical pedal and the in-memory motion lease.
exec python -m uvicorn app:app --host 127.0.0.1 --port "$WORKSTATION_PORT" \
  --workers 1 --log-level info
