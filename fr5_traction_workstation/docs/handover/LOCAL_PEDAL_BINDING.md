# 兼容模式：绑定非 CM6K 踏板

默认通用数字键模式不需要此设置。只有主动设置 `FR5_HOLD_INPUT_MODE=device` 使用旧设备输入时，才应用下列绑定。

WSL 与原生 Ubuntu 一体机共用 `run_workstation.sh`。桌面图标调用的入口也走这里。每台机器各自保存一条设备链接，不在 Git 仓库写死某台机器的路径。未设本机配置时沿用 CM6K 自动发现；配置了路径而设备不在时，不改选其他键盘。无效配置会拒绝启动工作站。已有显式 `FR5_FOOT_PEDAL_DEVICE` 环境变量仍优先。

1. 不启动正式工作站或 ROS 控制程序。插入接收器，核对插拔前后 `/dev/input/by-id/`；WSL 需先转接到 Ubuntu，原生 Ubuntu 不需要 USB/IP。核实实际发出主键盘 1、2 的那个 `-event-kbd` 接口，别选普通键盘或鼠标接口。无唯一的 by-id 时，选实际固定 USB 口的 `/dev/input/by-path/` 键盘链接；不要用易变的 event 编号。
2. 以实际运行工作站的普通账号保存配置。若设备不可读，只为该账号和经过核验的接收器接口设置最小读权限；不要全局开放输入设备，也不要只凭共享 USB 编号选设备。

   ```bash
   cfg="${XDG_CONFIG_HOME:-$HOME/.config}/fr5-traction"
   mkdir -p -- "$cfg"
   # 将下行替换成这台机器上核实过的稳定键盘链接。
   # 已有配置时先备份，不覆盖其他设备的配置。
   path='/dev/input/by-id/替换为已核实的接收器-event-kbd'
   if test -r "$path" && test -c "$path" && test ! -e "$cfg/pedal-device" && test ! -L "$cfg/pedal-device"; then
     ( umask 077; set -C; printf '%s\n' "$path" > "$cfg/pedal-device" )
   else
     printf '%s\n' '踏板路径不可读，或已有配置；没有写入。' >&2
   fi
   ```

3. 不连机械臂，用同一个普通账号运行本项目离线预检：`FR5_FOOT_PEDAL_DEVICE="$path" bash scripts/check_local_env.sh`，看“双脚踏板”一行。预检只能确认可读，不替代实物验收。
4. 离线记录两脚的按下、保持和松开。长按期间操作系统的重复事件可存在，但不能出现反复松开再按下的脉冲。保持踩住时，只中断踏板无线、不要拔接收器，检查状态是否及时清到释放或断开，恢复后是否不会自行重新按下。若按下状态卡住、超时未清除或恢复自行启动，不要用于正式运动。网页模拟通过不能替代该检查。

本次改动只选择输入设备，不改变任何运动、停止或控制柜保护逻辑。
