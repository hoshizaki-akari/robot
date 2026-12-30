#!/usr/bin/env bash
# One-click native Ubuntu supervisor: ROS 2 + FastAPI + dedicated Firefox.
# Closing the dedicated Firefox window stops both background services.
set -Eeuo pipefail

KIOSK_SESSION=0
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
case "${1:-}" in
  --kiosk) exec bash "$PROJECT_DIR/scripts/tablet_kiosk_session.sh" ;;
  --kiosk-worker) KIOSK_SESSION=1 ;;
  "") ;;
  *) printf '用法：%s [--kiosk]\n' "$0" >&2; exit 2 ;;
esac

WORKSPACE_ROOT="$(cd "$PROJECT_DIR/.." && pwd)"
RUN_DIR="${XDG_RUNTIME_DIR:-/tmp}/fr5-traction-$UID"
LOG_DIR="$HOME/.local/state/fr5-traction/logs"
PROFILE_DIR="$HOME/.local/share/fr5-traction/firefox-profile"
PORT="${WORKSTATION_PORT:-8081}"
ROBOT_IP="${FR5_ROBOT_IP:-192.168.57.2}"
FR5_SDK_PYTHON_PATH="${FR5_SDK_PYTHON_PATH:-$PROJECT_DIR/vendor/fairino-python-sdk/linux}"
FR5_TRACTION_DATA_DIR="${FR5_TRACTION_DATA_DIR:-$PROJECT_DIR/debug/traction_sessions}"
FR5_VENV_DIR="${FR5_VENV_DIR:-$WORKSPACE_ROOT/.venv}"
FR5_ROS_WS="$PROJECT_DIR/ros2_overlay"
ROS_PID=""
WEB_PID=""
FIREFOX_PID=""
SPLASH_PID=""
DRIVER_CONNECTED=0
CONNECTING=0
ROS_ATTEMPT=0
ROS_START_BLOCKED=0
NEXT_ROS_ATTEMPT=0
DRIVER_DEADLINE=0

mkdir -p "$RUN_DIR" "$LOG_DIR" "$PROFILE_DIR"
START_STAMP="$(date +%Y%m%d_%H%M%S)-$$"
LAUNCH_ID="$START_STAMP"
ROS_LOG="$LOG_DIR/ros_$START_STAMP.log"
WEB_LOG="$LOG_DIR/web_$START_STAMP.log"
FIREFOX_LOG="$LOG_DIR/firefox_$START_STAMP.log"
STARTUP_LOG="$LOG_DIR/startup_$START_STAMP.log"

hide_splash() {
  if [[ -n "$SPLASH_PID" ]]; then
    kill -TERM "$SPLASH_PID" 2>/dev/null || true
    wait "$SPLASH_PID" 2>/dev/null || true
    SPLASH_PID=""
  fi
}

show_error() {
  local message="$1"
  hide_splash
  printf '%b\n' "$message" >&2
  if (( ! KIOSK_SESSION )); then
    zenity --error --title="骨伤牵引机器人工作站" --text="$message" 2>/dev/null || true
  fi
}

if [[ ! "$PORT" =~ ^[0-9]{1,5}$ ]] || (( 10#$PORT < 1 || 10#$PORT > 65535 )); then
  show_error "WORKSTATION_PORT 须为 1 到 65535 之间的端口。"
  exit 2
fi
URL="http://127.0.0.1:$((10#$PORT))/"

exec 9>"$RUN_DIR/supervisor.lock"
if ! flock -n 9; then
  if (( KIOSK_SESSION )); then
    show_error "工作站已在另一个会话运行，请退出原工作站后重试。"
    exit 4
  fi
  notify-send "骨伤牵引机器人工作站" "工作站已启动，请使用已有界面。" 2>/dev/null || true
  exit 0
fi

group_alive() {
  kill -0 -- "-$1" 2>/dev/null || kill -0 "$1" 2>/dev/null
}

stop_group() {
  local process_id="$1"
  [[ -n "$process_id" ]] || return 0
  group_alive "$process_id" || return 0
  kill -INT -- "-$process_id" 2>/dev/null || kill -INT "$process_id" 2>/dev/null || true
  for _ in {1..30}; do
    group_alive "$process_id" || return 0
    sleep 0.1
  done
  kill -TERM -- "-$process_id" 2>/dev/null || kill -TERM "$process_id" 2>/dev/null || true
  for _ in {1..30}; do
    group_alive "$process_id" || return 0
    sleep 0.1
  done
  ! group_alive "$process_id"
}

cleanup() {
  trap - EXIT INT TERM
  hide_splash
  [[ -n "$FIREFOX_PID" ]] && kill -TERM "$FIREFOX_PID" 2>/dev/null || true
  stop_group "$WEB_PID" || printf '未能确认网页进程组已退出：%s\n' "$WEB_PID" >&2
  stop_group "$ROS_PID" || printf '未能确认 ROS 进程组已退出：%s\n' "$ROS_PID" >&2
}
trap cleanup EXIT
trap 'exit 0' INT TERM

splash_args=()
if (( KIOSK_SESSION )); then
  splash_args+=(--fullscreen)
fi
if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" && -r "$PROJECT_DIR/scripts/tablet_splash.py" ]]; then
  /usr/bin/python3 "$PROJECT_DIR/scripts/tablet_splash.py" "${splash_args[@]}" 9>&- >>"$STARTUP_LOG" 2>&1 &
  SPLASH_PID=$!
fi

for required in \
  /opt/ros/humble/setup.bash \
  "$FR5_ROS_WS/install/setup.bash" \
  "$FR5_VENV_DIR/bin/activate" \
  "$FR5_SDK_PYTHON_PATH/fairino/Robot.py"; do
  if [[ ! -f "$required" ]]; then
    show_error "部署不完整，缺少：$required\n请重新运行 scripts/tablet_setup_env.sh。"
    exit 2
  fi
done

if ! command -v firefox >/dev/null 2>&1; then
  show_error "没有找到 Firefox，请先安装 Firefox。"
  exit 2
fi
if command -v snap >/dev/null 2>&1 && snap list firefox >/dev/null 2>&1; then
  # Ubuntu 22.04 normally ships Firefox as a confined snap. Keep the dedicated
  # profile in the snap-writable area so kiosk startup is reliable.
  PROFILE_DIR="$HOME/snap/firefox/common/fr5-traction-profile"
  mkdir -p "$PROFILE_DIR"
fi

export FR5_SDK_PYTHON_PATH FR5_TRACTION_DATA_DIR FR5_VENV_DIR FR5_ROS_WS
# The web shutdown endpoint signals this supervisor. Its cleanup trap then
# closes Firefox and stops both FastAPI and the ROS 2 control process groups.
export FR5_WORKSTATION_SUPERVISOR_PID="$$"

# Render the local UI even while the controller is still booting. RosBridge
# discovers live ROS publishers later; it never synthesizes robot feedback.
setsid bash "$PROJECT_DIR/run_workstation.sh" 9>&- >"$WEB_LOG" 2>&1 &
WEB_PID=$!
web_probe_error=""
web_is_ready() {
  if ! grep -Fq "Uvicorn running on ${URL%/}" "$WEB_LOG"; then
    web_probe_error="尚未收到网页进程的监听确认"
    return 1
  fi
  web_probe_error="$(curl --noproxy '*' --max-time 1 -fsS --output /dev/null "$URL" 2>&1)"
}
for _ in {1..60}; do
  kill -0 "$WEB_PID" 2>/dev/null || {
    if wait "$WEB_PID" && grep -Fxq "工作站已在运行：$URL" "$WEB_LOG"; then
      WEB_PID=""
      if (( KIOSK_SESSION )); then
        show_error "网页已由另一个工作站进程提供，请关闭原工作站后重试。\n日志：$WEB_LOG"
        exit 4
      fi
      notify-send "骨伤牵引机器人工作站" "工作站已启动，请使用已有界面。$URL" 2>/dev/null || true
      exit 0
    fi
    show_error "网页服务启动失败。\n日志：$WEB_LOG"
    exit 5
  }
  web_is_ready && break
  sleep 0.25
done
if ! web_is_ready; then
  show_error "网页服务在规定时间内没有就绪。\n${web_probe_error:-本机 HTTP 请求未通过}\n日志：$WEB_LOG"
  exit 5
fi

proxy_preference='user_pref("network.proxy.type", 0);'
# This dedicated Firefox profile serves only the local workstation.
if [[ "$(tail -n 1 "$PROFILE_DIR/user.js" 2>/dev/null || true)" != "$proxy_preference" ]]; then
  printf '\n%s\n' "$proxy_preference" >> "$PROFILE_DIR/user.js"
fi
notify-send "骨伤牵引机器人工作站" "正在打开操作页面，等待机械臂连接。" 2>/dev/null || true
firefox --kiosk --no-remote --profile "$PROFILE_DIR" "${URL}?launch=$LAUNCH_ID" 9>&- >"$FIREFOX_LOG" 2>&1 &
FIREFOX_PID=$!

log_startup() {
  printf '%s %s\n' "$(date --iso-8601=seconds)" "$1" >> "$STARTUP_LOG"
}

browser_deadline=$((SECONDS + 30))
while ! grep -Fq "GET /api/health?launch_ready=$LAUNCH_ID HTTP/1.1\" 200 " "$WEB_LOG"; do
  if ! kill -0 "$FIREFOX_PID" 2>/dev/null; then
    firefox_status=0
    wait "$FIREFOX_PID" || firefox_status=$?
    FIREFOX_PID=""
    show_error "Firefox 在工作站页面载入前退出（退出码 $firefox_status）。\n浏览器日志：$FIREFOX_LOG"
    tail -n 6 -- "$FIREFOX_LOG" >&2 || true
    exit 6
  fi
  if ! kill -0 "$WEB_PID" 2>/dev/null || (( SECONDS >= browser_deadline )); then
    show_error "Firefox 未确认载入工作站页面。\n网页日志：$WEB_LOG\n浏览器日志：$FIREFOX_LOG"
    exit 6
  fi
  sleep 0.15
done
hide_splash

log_startup "网页已启动，等待机械臂 $ROBOT_IP:20003；关闭界面将取消等待。"
while kill -0 "$FIREFOX_PID" 2>/dev/null; do
  if ! kill -0 "$WEB_PID" 2>/dev/null; then
    show_error "网页服务已退出。\n日志：$WEB_LOG"
    exit 5
  fi

  if [[ "$CONNECTING" -eq 1 ]]; then
    # A connected driver may already have acquired control/calibrated. Never
    # restart it automatically after a runtime fault or dropped connection.
    if grep -q "FR5 direct driver connected" "$ROS_LOG" 2>/dev/null; then
      DRIVER_CONNECTED=1
      CONNECTING=0
      log_startup "机械臂驱动已连接；后续运行故障不自动重启控制栈。"
    elif ! kill -0 "$ROS_PID" 2>/dev/null ||
         grep -qE 'fr5_direct_driver_node.py.*process has died' "$ROS_LOG" 2>/dev/null ||
         (( SECONDS >= DRIVER_DEADLINE )); then
      CONNECTING=0
      launch_status=0
      if ! kill -0 "$ROS_PID" 2>/dev/null; then
        wait "$ROS_PID" 2>/dev/null || launch_status=$?
      fi
      if stop_group "$ROS_PID"; then
        wait "$ROS_PID" 2>/dev/null || true
        ROS_PID=""
        if [[ "$launch_status" -eq 4 ]]; then
          ROS_START_BLOCKED=1
          log_startup "已有 FR5 控制栈运行，保留网页并暂停自动重试。日志：$ROS_LOG"
          notify-send "骨伤牵引机器人工作站" "已有控制栈，请停止原服务后重新打开工作站。" 2>/dev/null || true
        else
          NEXT_ROS_ATTEMPT=$((SECONDS + 3))
          log_startup "机械臂尚未完成初始化，保留网页，清理本次启动后重试。日志：$ROS_LOG"
        fi
      else
        ROS_START_BLOCKED=1
        log_startup "未能确认本次 ROS 进程组已退出，保留网页并暂停自动重试。日志：$ROS_LOG"
        notify-send "骨伤牵引机器人工作站" "未确认旧控制进程退出，请检查启动日志。" 2>/dev/null || true
      fi
    fi
  elif [[ "$DRIVER_CONNECTED" -eq 0 && "$ROS_START_BLOCKED" -eq 0 ]] &&
       (( SECONDS >= NEXT_ROS_ATTEMPT )); then
    # Probe only the command endpoint, never claim the single-owner 20004
    # state stream. No SDK process exists until the controller port is up.
    if timeout 2 bash -c 'exec 3<>"/dev/tcp/$1/20003"' _ "$ROBOT_IP" 2>/dev/null; then
      # Closing Firefox during a probe must not start a late hardware owner.
      kill -0 "$FIREFOX_PID" 2>/dev/null || break
      ROS_ATTEMPT=$((ROS_ATTEMPT + 1))
      ROS_LOG="$LOG_DIR/ros_${START_STAMP}_attempt${ROS_ATTEMPT}.log"
      setsid bash "$PROJECT_DIR/scripts/start_ros_stack.sh" 2 9>&- >"$ROS_LOG" 2>&1 &
      ROS_PID=$!
      CONNECTING=1
      DRIVER_DEADLINE=$((SECONDS + 45))
      log_startup "启动机械臂连接，第${ROS_ATTEMPT}次。日志：$ROS_LOG"
    else
      NEXT_ROS_ATTEMPT=$((SECONDS + 3))
    fi
  elif [[ "$DRIVER_CONNECTED" -eq 1 && "$ROS_START_BLOCKED" -eq 0 && -n "$ROS_PID" ]] &&
       ! kill -0 "$ROS_PID" 2>/dev/null; then
    if stop_group "$ROS_PID"; then
      wait "$ROS_PID" 2>/dev/null || true
      ROS_PID=""
    else
      ROS_START_BLOCKED=1
    fi
    log_startup "运行中的控制栈已退出，保留网页；请检查故障后手动重新启动软件。"
  fi
  sleep 0.5
done
firefox_status=0
wait "$FIREFOX_PID" 2>/dev/null || firefox_status=$?
FIREFOX_PID=""
if (( firefox_status != 0 )); then
  log_startup "工作站窗口启动或运行失败，Firefox 退出码 $firefox_status。日志：$FIREFOX_LOG"
  show_error "Firefox 工作站窗口启动或运行失败（退出码 $firefox_status）。\n日志：$FIREFOX_LOG"
  exit 6
fi
