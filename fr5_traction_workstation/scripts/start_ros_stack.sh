#!/usr/bin/env bash
set -eo pipefail

# ROS 2 Humble's setup script reads AMENT_TRACE_SETUP_FILES while nounset is
# active. Source the ROS environments without nounset, then restore strict
# mode for the actual launch and parameter handling below.
source /opt/ros/humble/setup.bash
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORKSPACE_ROOT="$(cd "$PROJECT_DIR/.." && pwd)"
FR5_SDK_PYTHON_PATH="${FR5_SDK_PYTHON_PATH:-$PROJECT_DIR/vendor/fairino-python-sdk/linux}"
DATA_DIR="${FR5_TRACTION_DATA_DIR:-debug/traction_sessions}"
DATA_DIR="$(python3 -c 'import sys; from pathlib import Path; print((Path(sys.argv[1]) / Path(sys.argv[2]).expanduser()).resolve())' "$PROJECT_DIR" "$DATA_DIR")"
VERSION_CHOICE="${1:-}"

if [[ -z "$VERSION_CHOICE" ]]; then
  if [[ -t 0 ]]; then
    echo "请选择版本：1=第一版稳定基线，2=当前按住移动版（默认2）"
    read -r VERSION_CHOICE
  else
    VERSION_CHOICE=2
  fi
fi
VERSION_CHOICE="${VERSION_CHOICE:-2}"

case "$VERSION_CHOICE" in
  1)
    ROS_WS="${FR5_BASELINE_WS:-$WORKSPACE_ROOT/runtimes/force_stable_v1}"
    VERSION_LABEL="版本1：稳定基线"
    ;;
  2)
    ROS_WS="$PROJECT_DIR/ros2_overlay"
    VERSION_LABEL="版本2：按住移动"
    ;;
  *)
    echo "版本选择无效，请输入 1 或 2。" >&2
    exit 2
    ;;
esac

echo "准备启动 $VERSION_LABEL。"
if [[ ! -f "$ROS_WS/install/setup.bash" ]]; then
  echo "FR5 ROS2 工作区不存在或尚未编译：$ROS_WS" >&2
  exit 2
fi
if [[ "$VERSION_CHOICE" == "2" ]]; then
  if [[ ! -f "$FR5_SDK_PYTHON_PATH/fairino/Robot.py" ]]; then
    echo "未找到法奥 Python SDK：$FR5_SDK_PYTHON_PATH" >&2
    echo "请先运行：bash $PROJECT_DIR/scripts/tablet_setup_env.sh" >&2
    exit 2
  fi
  source "$ROS_WS/install/setup.bash"
else
  source "$ROS_WS/install/setup.bash"
fi
set -u

RUN_DIR="${XDG_RUNTIME_DIR:-/tmp}/fr5-traction-$UID"
mkdir -p -- "$RUN_DIR"
exec 9>"$RUN_DIR/ros-stack.lock"
if ! flock -n 9; then
  echo "FR5 控制栈已在启动或运行。请先在原启动入口停止，再重新启动。" >&2
  exit 4
fi

# Identify actual executables, including the known Python entry points.
# A second launch must not interrupt an active controller or an offline
# test in a different ROS domain.
collect_stack_pids() {
  local cmdline executable first arg file_prefix domain
  local -a process_args
  for cmdline in /proc/[0-9]*/cmdline; do
    [[ -O "$cmdline" ]] || continue
    mapfile -d '' -t process_args 2>/dev/null < "$cmdline" || continue
    (("${#process_args[@]}" > 0)) || continue
    first=0
    executable="${process_args[0]##*/}"
    if [[ "$executable" == python* && -n "${process_args[1]:-}" ]]; then
      first=1
      executable="${process_args[1]##*/}"
    fi
    file_prefix="${cmdline%/*}"
    case "$executable" in
      ros2)
        [[ "${process_args[first + 1]:-}" == launch &&
           "${process_args[first + 2]:-}" == fr_traction &&
           "${process_args[first + 3]:-}" == traction_system.launch.py ]] || continue
        ;;
      fr5_direct_driver_node.py)
        ;;
      traction_manager_node|traction_controller_node)
        domain=0
        if [[ -r "$file_prefix/environ" ]]; then
          while IFS= read -r -d '' arg; do
            if [[ "$arg" == ROS_DOMAIN_ID=* ]]; then
              domain="${arg#*=}"
              domain="${domain:-0}"
              break
            fi
          done 2>/dev/null < "$file_prefix/environ" || continue
          [[ "$domain" == "${ROS_DOMAIN_ID:-0}" ]] || continue
        fi
        ;;
      *) continue ;;
    esac
    printf '%s\n' "${file_prefix##*/}"
  done
}

existing_pids="$(collect_stack_pids)"
if [[ -n "$existing_pids" ]]; then
  echo "已有 FR5 驱动或同一 ROS 域的控制器在运行，请在原启动入口停止后再试。相关 PID：${existing_pids//$'\n'/, }" >&2
  exit 4
fi

exec ros2 launch fr_traction traction_system.launch.py \
  robot_ip:="${FR5_ROBOT_IP:-192.168.57.2}" \
  sdk_python_path:="$FR5_SDK_PYTHON_PATH" \
  zero_sensor_on_activate:="${FR5_ZERO_SENSOR_ON_ACTIVATE:-true}" \
  use_web_bridge:=false \
  use_rviz:="${FR5_USE_RVIZ:-false}" \
  data_directory:="$DATA_DIR"
