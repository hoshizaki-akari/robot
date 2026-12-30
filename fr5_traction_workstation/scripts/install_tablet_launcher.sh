#!/usr/bin/env bash
# Install the desktop icon or select the dedicated workstation login session.
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
launcher="$PROJECT_DIR/scripts/tablet_start.sh"
if [[ ! -r "$launcher" ]]; then
  printf '找不到工作站启动脚本：%s\n' "$launcher" >&2
  exit 1
fi

action="${1:-}"
case "$action" in
  ""|--kiosk|--restore-desktop) ;;
  *) printf '用法：%s [--kiosk | --restore-desktop]\n' "$0" >&2; exit 2 ;;
esac

backup_dir="${XDG_STATE_HOME:-$HOME/.local/state}/fr5-traction"
session_backup="$backup_dir/tablet-previous-session"
account_service=org.freedesktop.Accounts
account_iface="$account_service.User"
account_path="/org/freedesktop/Accounts/User$UID"

get_session_property() {
  busctl --system get-property "$account_service" "$account_path" "$account_iface" "$1" |
    python3 -c 'import shlex,sys; print(shlex.split(sys.stdin.read())[1])'
}

select_session() {
  sudo busctl --system call "$account_service" "$account_path" "$account_iface" SetSessionType s "$2" >/dev/null &&
    sudo busctl --system call "$account_service" "$account_path" "$account_iface" SetSession s "$1" >/dev/null
}

if [[ -n "$action" && "$EUID" -eq 0 ]]; then
  printf '请用一体机自动登录的普通账号运行脚本，脚本会在需要时调用 sudo。\n' >&2
  exit 2
fi

if [[ "$action" == --restore-desktop ]]; then
  if [[ ! -f "$session_backup" ]]; then
    printf '没有保存的原登录会话。可以在登录界面的齿轮菜单选择 Ubuntu。\n' >&2
    exit 2
  fi
  mapfile -t previous < "$session_backup"
  select_session "${previous[0]}" "${previous[1]}"
  printf '已恢复原登录会话，下次登录生效。\n'
  exit 0
fi

desktop_dir="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
if [[ -z "$desktop_dir" || "$desktop_dir" == "$HOME" ]]; then
  desktop_dir="$HOME/Desktop"
fi
if [[ "$action" == --kiosk ]]; then
  for helper in tablet_kiosk_session.sh tablet_splash.py; do
    if [[ ! -r "$PROJECT_DIR/scripts/$helper" ]]; then
      printf '专用登录所需文件缺失：%s\n' "$PROJECT_DIR/scripts/$helper" >&2
      exit 2
    fi
  done
  if ! command -v openbox >/dev/null || ! /usr/bin/python3 -c 'import gi; gi.require_version("Gtk", "3.0")' 2>/dev/null; then
    printf '请先安装依赖：sudo apt install openbox python3-gi gir1.2-gtk-3.0\n' >&2
    exit 2
  fi
  previous_name="$(get_session_property Session)"
  previous_type="$(get_session_property SessionType)"
  mkdir -p -- "$backup_dir"
  if [[ "$previous_name" != fr5-workstation ]]; then
    printf '%s\n%s\n' "$previous_name" "$previous_type" > "$session_backup"
  fi
  temporary="$(mktemp)"
else
  mkdir -p -- "$desktop_dir"
  temporary="$(mktemp "$desktop_dir/.fr5-launcher.XXXXXX")"
fi
trap 'rm -f -- "$temporary"' EXIT

python3 - "$launcher" "$action" > "$temporary" <<'PY'
import sys

argument = "".join("\\" + char if char in '\\"$`' else char for char in sys.argv[1])
argument = argument.replace("\\", "\\\\").replace("%", "%%").replace("\n", "\\n")
if sys.argv[2] == "--kiosk":
    print(f'''[Desktop Entry]
Type=Application
Name=FR5 工作站
Comment=工作站专用登录会话
Exec=/bin/bash "{argument}" --kiosk
TryExec=/usr/bin/openbox
DesktopNames=FR5;''')
else:
    print(f'''[Desktop Entry]
Type=Application
Name=骨伤牵引机器人工作站
Comment=启动 FR5 控制和触摸屏工作站
Exec=/usr/bin/env no_proxy=127.0.0.1,localhost NO_PROXY=127.0.0.1,localhost /bin/bash "{argument}"
Icon=applications-engineering
Terminal=false
Categories=Utility;
StartupNotify=true''')
PY

if [[ "$action" == --kiosk ]]; then
  sudo install -m 644 -- "$temporary" /usr/share/xsessions/fr5-workstation.desktop
  if ! select_session fr5-workstation x11; then
    select_session "$previous_name" "$previous_type" || true
    printf '设置默认登录会话失败。也可在 GDM 登录界面选择 FR5 工作站。\n' >&2
    exit 1
  fi
  printf '已选择 FR5 工作站登录会话，下次登录生效。现有自动登录配置保持生效。\n'
  exit 0
fi

desktop_file="$desktop_dir/骨伤牵引机器人工作站.desktop"
if [[ -e "$desktop_file" ]] && ! cmp -s -- "$desktop_file" "$temporary"; then
  mkdir -p -- "$backup_dir"
  cp -- "$desktop_file" "$backup_dir/tablet-launcher.previous.desktop"
fi
chmod 755 -- "$temporary"
mv -fT -- "$temporary" "$desktop_file"
gio set "$desktop_file" metadata::trusted true >/dev/null 2>&1 || true
printf '桌面图标：%s\n启动脚本：%s\n' "$desktop_file" "$launcher"
