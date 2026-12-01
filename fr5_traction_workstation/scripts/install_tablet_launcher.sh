#!/usr/bin/env bash
# Refresh the desktop launcher from this checkout without touching services.
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
launcher="$PROJECT_DIR/scripts/tablet_start.sh"
if [[ ! -r "$launcher" ]]; then
  printf '找不到工作站启动脚本：%s\n' "$launcher" >&2
  exit 1
fi

desktop_dir="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
if [[ -z "$desktop_dir" || "$desktop_dir" == "$HOME" ]]; then
  desktop_dir="$HOME/Desktop"
fi
mkdir -p -- "$desktop_dir"
desktop_file="$desktop_dir/骨伤牵引机器人工作站.desktop"
temporary="$(mktemp "$desktop_dir/.fr5-launcher.XXXXXX")"
trap 'rm -f -- "$temporary"' EXIT

python3 - "$launcher" > "$temporary" <<'PY'
import sys

argument = "".join("\\" + char if char in '\\"$`' else char for char in sys.argv[1])
argument = argument.replace("\\", "\\\\").replace("%", "%%").replace("\n", "\\n")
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

if [[ -e "$desktop_file" ]] && ! cmp -s -- "$desktop_file" "$temporary"; then
  backup_dir="${XDG_STATE_HOME:-$HOME/.local/state}/fr5-traction"
  mkdir -p -- "$backup_dir"
  cp -- "$desktop_file" "$backup_dir/tablet-launcher.previous.desktop"
fi
chmod 755 -- "$temporary"
mv -fT -- "$temporary" "$desktop_file"
gio set "$desktop_file" metadata::trusted true >/dev/null 2>&1 || true
printf '桌面图标：%s\n启动脚本：%s\n' "$desktop_file" "$launcher"
