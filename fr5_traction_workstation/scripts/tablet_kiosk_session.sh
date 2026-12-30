#!/usr/bin/env bash
# GDM owns this process. Keep it alive if the application fails to start.
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GDK_BACKEND=x11 MOZ_ENABLE_WAYLAND=0
LOG_DIR="$HOME/.local/state/fr5-traction/logs"
SESSION_LOG="$(mkdir -p -- "$LOG_DIR" && mktemp "$LOG_DIR/kiosk-session-XXXXXXXX.log")" ||
  SESSION_LOG="$(mktemp "${XDG_RUNTIME_DIR:-/tmp}/fr5-kiosk-session-XXXXXXXX.log")" || exit 1
OPENBOX_PID=""
WORKER_PID=""
RECOVERY_PID=""

cleanup() {
  local pid
  for pid in "$WORKER_PID" "$RECOVERY_PID" "$OPENBOX_PID"; do
    [[ -n "$pid" ]] || continue
    kill -TERM "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 0' TERM INT

while :; do
  printf '%s 启动 FR5 工作站\n' "$(date --iso-8601=seconds)" >>"$SESSION_LOG"
  if [[ -z "$OPENBOX_PID" ]] || ! kill -0 "$OPENBOX_PID" 2>/dev/null; then
    OPENBOX_PID=""
    if command -v openbox >/dev/null 2>&1; then
      openbox >>"$SESSION_LOG" 2>&1 &
      OPENBOX_PID=$!
    else
      printf '缺少 Openbox，请按 ASUS 部署指南安装依赖。\n' >>"$SESSION_LOG"
    fi
  fi
  worker_status=1
  if [[ -n "$OPENBOX_PID" ]] && kill -0 "$OPENBOX_PID" 2>/dev/null; then
    bash "$SCRIPT_DIR/tablet_start.sh" --kiosk-worker >>"$SESSION_LOG" 2>&1 &
    WORKER_PID=$!
    worker_status=0
    wait "$WORKER_PID" || worker_status=$?
    WORKER_PID=""
  fi
  if (( worker_status == 0 )); then
    exit 0
  fi

  printf '%s 启动程序退出，状态码 %s。\n' "$(date --iso-8601=seconds)" "$worker_status" >>"$SESSION_LOG"
  /usr/bin/python3 "$SCRIPT_DIR/tablet_splash.py" --fullscreen --recovery-log "$SESSION_LOG" 2>>"$SESSION_LOG" &
  RECOVERY_PID=$!
  recovery_status=0
  wait "$RECOVERY_PID" || recovery_status=$?
  RECOVERY_PID=""
  case "$recovery_status" in
    10) ;;
    11) exit 0 ;;
    *)
      # Even if GTK cannot draw the recovery screen, stay in the session.
      # An operator can use another VT to restore the previous login session.
      printf '无法显示恢复窗口。可按 Ctrl+Alt+F3 进入维护终端。\n' >>"$SESSION_LOG"
      while :; do
        sleep 60 &
        RECOVERY_PID=$!
        wait "$RECOVERY_PID" || true
        RECOVERY_PID=""
      done
      ;;
  esac
done
