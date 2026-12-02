# 本机现状、验证记录与下一步

检查日期：2026-10-26（Asia/Shanghai）。项目：`/home/zhj/projects/robot/fr5_traction_workstation`，Git 根目录 `/home/zhj/projects/robot`。这是接手时快照，后续运行前需重新核对。

## 1. 已确认的机器状态

| 项目 | 本次结果 |
| --- | --- |
| 系统 | Ubuntu 22.04.5 LTS，x86_64，WSL2；内核 `6.18.54.1-microsoft-standard-WSL2` |
| 分支/基线 | `feat/multi-mode-traction`，HEAD `881117c007c1b77e722c9e5879975f7bf3977d4b` |
| Git 原有改动 | 两个 tests 文件的嵌套 with 合并，未改测试语义；本次保留 |
| ROS | `/opt/ros/humble` 存在；source 后 rclpy、自定义消息/服务导入成功，未调用 rclpy.init |
| 当前 ROS 包路径 | source 推荐 overlay 后 `fr_traction` 指向 `ros2_overlay/install/fr_traction` |
| Python | 系统/父级 venv 均为 3.10.12，venv `include-system-site-packages=true` |
| 网页依赖 | FastAPI 0.116.1、uvicorn 0.35.0、websockets 15.0.1、pydantic 2.11.7、ruff 0.16.5，与 requirements 一致 |
| 测试依赖 | pytest 8.4.2、g++/gtest 可用；httpx 未安装，不依赖 TestClient 完成此次 HTTP 验证 |
| SDK | vendor 文件存在，HEAD 为部署脚本固定值 `62add0e6b7c7d2e157beaaa4485042c9d54e1f84` |
| SDK 导入 | 通过 driver `_load_robot_sdk` 成功，未构造 Robot.RPC；直接 import SDK 因无 Cython 失败，这是 loader 已处理的兼容点 |
| ROS 描述/编译产物 | `fairino_description`、overlay build/install 存在；overlay BUILD_TESTING=OFF，项目根另一套 build 的 BUILD_TESTING=ON |
| 服务/进程 | 初次检查未发现工作站 uvicorn、牵引 driver/manager/controller 或旧真机服务；未见 8081 监听 |
| 持久化设置 | 检查时未见 `~/.local/state/fr5-traction`，未发现本用户已有零位/参数文件；现场仍需再查 |
| WSL 网络 | eth0 `192.168.21.161/20`，默认经 `192.168.16.1`；`ip route get 192.168.58.2` 同样走该默认网关 |

首轮接手时的 WSL 路由输出只说明 Linux 将包交给宿主方向，不能证明宿主已配置机器人有线网卡，也不能据此断定连通或不通。首轮没有 ping、探测机器人 TCP 端口、读取控制箱状态或检查 Windows 网卡。之后为现场准备所做的完整编译、软件联调与 Windows 检查见第 5 节。

## 2. 实际执行的离线验证

| 检查 | 结果 | 覆盖与限制 |
| --- | --- | --- |
| `bash scripts/run_checks.sh` | 通过，25 个 unittest | compileall、ruff、网页/API/bridge/配置源码合约；不启动 ROS 或硬件 |
| driver `pytest` | 21 通过 | 假 SDK 的零位、原生拖拽、使能/模式、停止/恢复和参考系；无实体连接 |
| 当前源码重新编译纯 C++ gtest | 51 通过、7 suites | 48 核心测试 + reference 的 3 个 finite_checks；没有复用旧二进制 |
| `bash -n run_workstation.sh scripts/*.sh` | 通过 | shell 语法；未运行安装和真机启动脚本 |
| 自定义 ROS 类型与 SDK loader 导入 | 通过 | 可加载接口，不证明 ROS graph、网络和真实硬件 |
| 禁用 bridge 的真实 uvicorn/HTTP/WS 检查 | 通过 | 127.0.0.1 临时 18082；检查后进程已停止 |

HTTP 检查对 `/`、`/assets/090105.js`、`/assets/robot_viewer.js`、本地 Three.js、base_link STL、`/api/state`、`/api/traction/history`、摘要 CSV 都得到 200；WS 得到 `connected=false` 的真实离线快照。`/api/health` 的 ok=false 符合禁用连接的预期。没有发任何运动/恢复/校准 POST，没有写入正式会话或设置。此次未做浏览器 WebGL/布局/JavaScript 执行验收。

核心测试编译到 `/tmp/fr5-handover-tests-V8Zhaq/offline_core_tests`，XML 为同目录 `results.xml`，临时目录以后可能被系统清理；永久依据是本记录和可复现命令。CONTROL.md 记录了 48 项核心测试的编译方式，本次另加入 reference 3 项检查，完整命令为：

```bash
cd /home/zhj/projects/robot/fr5_traction_workstation
HANDOVER_TEST_DIR="$(mktemp -d /tmp/fr5-handover-tests-XXXXXX)"
g++ -std=c++17 -O2 -pthread \
  -Iros2_overlay/src/fr_traction/include \
  -Iros2_overlay/reference/fairino_hardware_include \
  ros2_overlay/src/fr_traction/src/traction_math.cpp \
  ros2_overlay/src/fr_traction/src/traction_state_machine.cpp \
  ros2_overlay/src/fr_traction/src/traction_safety.cpp \
  ros2_overlay/src/fr_traction/src/traction_controller_core.cpp \
  ros2_overlay/src/fr_traction/src/direction_correction.cpp \
  ros2_overlay/src/fr_traction/test/test_traction_math.cpp \
  ros2_overlay/src/fr_traction/test/test_traction_state_machine.cpp \
  ros2_overlay/src/fr_traction/test/test_traction_safety.cpp \
  ros2_overlay/src/fr_traction/test/test_traction_controller_core.cpp \
  ros2_overlay/src/fr_traction/test/test_traction_synthetic_pipeline.cpp \
  ros2_overlay/src/fr_traction/test/test_direction_correction.cpp \
  ros2_overlay/reference/fairino_hardware_test/test_finite_checks.cpp \
  -lgtest_main -lgtest -o "$HANDOVER_TEST_DIR/offline_core_tests"
"$HANDOVER_TEST_DIR/offline_core_tests" --gtest_brief=1 \
  --gtest_output="xml:$HANDOVER_TEST_DIR/results.xml"
```

这是首轮接手的纯算法/参考函数测试，不编译 manager/controller ROS 节点或 legacy 硬件插件。首轮未做全套 colcon build/test；之后的正式四包重新编译及真实软件节点联调见第 5 节。改 ROS 代码时仍应按 RUNBOOK 重建推荐工作区。

## 3. 接手时识别、尚未修改的问题

以下不影响本次文档交付，后续任务应按涉及范围处理；静态推导的现场后果没有在硬件上复现。

| 问题 | 证据入口 | 后续从何下手 |
| --- | --- | --- |
| POSITION_HOLD 发生安全故障时缺少 FAULT 转换 | `can_transition` 未包含 hold，`check_safety` 却检查它 | 状态边、enter_fault 与服务/UI 联动测试；详见 CONTROL |
| direction_correction_mode=off 可能持续暂停恒力 | estimate 默认 SENSOR_HOLD，manager 恒力分支只发 RELEASING | 给关闭方向修正定义正确固定方向语义，补 manager 组合验证 |
| 正常 stop 后保留方向直接重新 start，可能没有新会话 CSV | stop finalize，start 无 begin_session | 明确重复启动的记录生命周期，补状态/数据集成测试 |
| 原生 drag ON 已执行但响应丢失时，异常清理曾可能漏发 OFF | 2026-10-27 已改为发送 ON 前占用控制权；Fake SDK 回归通过 | 软件缺口已修；实机故障注入未执行，详见 HARDWARE |
| 回零六维位姿插值时长只按 XYZ 计算 | driver `_start_return_to_pose` 与 `_send_motion` 的 return 分支 | 同位移不同姿态/角速度和路径约束需独立审查 |
| healthy/READY、frame 名称的能力边界 | driver 本地锁存健康；reference timeout 可沿用旧值 | 不以 bool、名称代替实际模式、传感器与参考系核验 |
| 预检存在漏项且缺项通常 exit 0；旧 runtime checker 用错话题 | 两个检查脚本 | 后续需要部署保障时改为明确退出状态、新鲜度和唯一发布者验证 |
| UI 登录是演示角色；服务端无真正会话认证 | JS users 与 app header 检查 | 对外访问前完成真实认证/授权；详见 WEB_AND_DATA |
| 数据目录可独立修改，但 HTTP 导出根固定 | manager data_directory vs app SESSION_ROOT | 新数据路径/迁移需求需统一配置与路径映射 |
| 默认无页面心跳强制保护；无完整仿真后端 | YAML `require_ui_heartbeat=false`、launch 仍直连 | 演示和停机语义需明确；不要以 use_sim_time 作为硬件隔离 |

`can_transition(POSITION_HOLD, FAULT)==false` 和默认 estimate 为 SENSOR_HOLD 已通过离线探针核对；manager 端到端后果仍需对应的组合场景验证。测试全通过说明已有测试场景通过，不能覆盖上表遗漏场景。

## 4. 下一次任务如何进入

- **改算法**：先读 CONTROL 的对应模式和参数流，确认改到主控制实例；保留基线数据，跑 C++ 回归，改到 ROS 状态/坐标时另做组合验证。
- **改界面**：读 WEB_AND_DATA，改 HTML/CSS/JS，跑 Python/UI 合约，再用禁用 bridge 的预览做浏览器检查；不要用假在线数值掩盖断线。
- **准备真机运行**：先按 HARDWARE/RUNBOOK 核对 Windows/WSL 或原生网卡、控制箱/传感器、单 SDK 所有者、零位和现场约束，再启动并验证 graph/反馈/READY。
- **做演示**：离线仅可展示布局和断线状态；动态三模式演示需真实设备或单独实现明确隔离的仿真数据源。本机尚未验收实际拖动方向、回零路径、100 Hz 或 1～100 N 性能。
- **迁移/备份**：代码不足以恢复机器状态；同时保存记录、operations、settings、zero_pose、SDK 固定版本和描述包来源，按新安装条件重新确认零位。

首轮接手只新增资料、自动入口和修正文档漂移，没有修改业务代码、控制参数或原有测试修改。后续完成任何实体验证，都应追加日期、实际机器、分支/提交、运行参数、记录 ID 与结果，替换“待现场确认”为真实证据。

## 5. 现场准备复查（2026-10-26）

为“本电脑到现场插机械臂运行”补做以下实际工作：

| 项目 | 结果 |
| --- | --- |
| 正式四包完整编译 | `fairino_description/fairino_msgs/fairino5_v6_moveit2_config/fr_traction` 全部成功，当前 overlay 产物已更新；BUILD_TESTING=OFF |
| 系统 ROS 依赖 | `rosdep check --from-paths ...fairino_msgs ...fr_traction --ignore-src --rosdistro humble` 满足全部依赖 |
| Python 缺项修复 | 当前用户安装 cffi 2.1.1、pycparser 3.11，补齐既有 PyNaCl 的依赖；系统 Python 与项目 venv 的 pip check 均无缺项 |
| 可复用离线预检 | 新增 `scripts/check_local_env.sh`，实际 7 组通过、exit 0、LOCAL_ENV_READY |
| 网页/驱动回归 | 本轮重新运行根 25 项 unittest、ruff/compileall，以及 driver 21 项假 SDK pytest，全通过 |
| 真实 ROS 软件节点联调 | 独立域 87、localhost only；新编译 manager/controller、robot_state_publisher、真实网页启动脚本完成状态交换；没有启动 driver |
| 隔离测试结果 | manager READY、controller healthy；144 帧速度全零；22 帧 TF 覆盖 6 个活动关节链；HTTP health/state connected=true，WS sequence 19→31→43 |
| 测试数据隔离 | 137 帧/话题的静止合成反馈仅在独立测试域；没有 prepare/start 或任何 POST，不构成实机反馈/牵引记录 |
| 清理 | 四个子进程均正常退出、PID 消失、临时网页端口 18083 已释放 |
| Windows 浏览器链路 | Edge 已安装；Windows 对 WSL 临时 127.0.0.1:18084 页面请求返回 200，临时服务已停止 |
| Windows 物理网口 | Realtek PCIe GbE Family Controller，名称“以太网”，ifIndex 13，GUID `6364643c-8787-4077-83a6-9042b445f162`，目前未插线 |
| 网络准备 | 已完成并独立复核专用 Ethernet 的持久 `192.168.58.10/24`、DHCP Disabled、无网关/手动DNS；Wi-Fi 默认路由保留。网线未插，结果 prepared_offline，未做真实通信验收 |

联调原始证据位于 Git 忽略目录 `debug/environment_checks/20261026/software_integration/` 的 result.json 和四份日志。该测试证明主软件进程可以启动、加载动态库、发现 ROS 接口并由真实 rclpy 桥接到网页，不能证明 SDK 与控制箱的实时通信或实际运动效果。

最终网络核验输出位于 `debug/environment_checks/20261026/windows_network.json`。Windows 最终备份为 `%LOCALAPPDATA%\fr5-traction\network_backup_20261026_164113_021.json`，最初 DHCP 记录也保留；重复 Apply 已可只读检查，不覆盖备份。初次通过裸进程名请求提权未完成；修复完整 `$PSHOME\powershell.exe` 路径与错误处理后，实际设置成功，未要求用户手动修改 UAC 策略。

本轮仍未连接机器人或执行硬件动作。有线网口离线预设已完成；插线后的活动地址/路由与 20003/20004 状态流，以及控制器/传感器实际状态，仍需按现场速查确认。网络脚本默认只查看；实际 Apply/Restore 才修改指定物理网口并需要管理员权限，已满足目标配置时 Apply 直接只读返回。

## 6. 省力拖拽启动故障修复（2026-10-27）

- 本聊天 WSL shell 连接已恢复，可访问项目与 Windows Downloads 的现场导出。
- 导出 `session_1793088080813`：模式2，249帧 MANUAL_SETUP + 1帧 FAULT，持续2.487秒；停止原因为启用状态未确认。代码只在 ON RPC 返回0后走到此原因，旧逻辑仅查询4次，名义约0.4秒。导出未包含控制器错误码/drag状态，具体硬件拒绝原因或延迟仍不能确定。
- 修复驱动的启用确认为默认2秒的可配置时间窗口，等待中继续校验实时反馈与控制器就绪；保留独立的短OFF确认窗口与失败去使能。同时修复ON已执行但响应超时导致漏关拖拽的问题，失败原因附加清理前控制器诊断。未加入、也没有需要回滚的提前限位/向安全区退回功能修改。
- 假SDK先复现6项新增回归在旧代码失败；修复后驱动30项pytest、修改文件ruff、根目录25项unittest/ruff/compileall通过。两份原有用户测试文件内容哈希保持不变。无C++算法改动。
- 正式 `ros2_overlay` 执行 `colcon build --symlink-install --packages-select fr_traction --cmake-args -DBUILD_TESTING=OFF` 成功；离线 `check_local_env.sh` 七组通过并输出 LOCAL_ENV_READY。预检同时提示当前 ROS_LOCALHOST_ONLY=0 和8081已有进程，未修改该环境或终止占用者。
- 只读查看到仍有旧ROS/网页进程：driver PID50247、manager PID50251、web PID50300，使用本项目 `ros2_overlay/install`；driver在1793088224（会话故障约141秒后）开始记录实时流过期。该后续断流与启动时未确认是两个时间点的问题，不能用后续断流反推本次故障原因。
- 本轮没有新建SDK连接、调用硬件服务或重启原有进程。Python install入口是源码符号链接，但已运行的Python进程持有旧代码；让修改生效需要现场确认机械臂静止、允许重新接管后重启正式ROS入口。重启并非只读操作，会配置参考系并清理遗留拖拽。浏览器/API源码未改。


## 7. 三模式流程更新（2026-10-27，用户要求停止追加测试）

当前实现为省力拖拽/目标牵引/卸力，自动启动基线、3N/2秒待机方向、30cm/2秒工具Z−搜索、±2.5N到位、<5N卸力停止；移除回零和软件实际受力超限故障。默认100N目标上限可经设置和ROS原子参数同步提高。结束/切模式/恢复不重校准。

停止追加测试前已完成：独立源码构建；56项C++功能回归、45项假SDK驱动回归、36项网页/API检查（含5项Node行为测试），以及10项独立domain89/localhost的真实manager/controller合成反馈集成场景通过。新增integration文件的ament_flake8/pep257已单独修复并通过，没有在用户要求停止后重跑测试。cppcheck被系统已知版本规则跳过，不能声称静态分析全覆盖。

真机仅订阅既有反馈：约100Hz、healthy=true、关节静止、原始力约31N而已去基线力约0.4N；不代表新运动验收。本轮未新建SDK连接，未发硬件服务，未重启现场进程；正式运行目录完成编译后，现有进程仍持有旧代码。现场准备好后重启ROS与网页，打开时保持绳带松弛，以获得一次新的启动基线。未提交或推送。

## 8. 实机震动与停止故障修正（2026-10-27）

现场记录 `session_1793092272605`：一次工具Z−搜索中速度诊断最高约0.230 m/s；目标43N阶段力约39–42N附近出现多次减速/再加速。`session_1793092349579` 以 `TARGET_TRACTION_STOPPED` 结束，随后当前manager在伺服停止服务响应失败后进入 `CARTESIAN_STOP_FAILED`。同一driver日志显示 `ServoMoveEnd` 连续返回14，两次重试均失败；仅凭日志不能确定厂商错误14的具体含义。该次退出记录先于故障回调，因此其summary本身没有FAULT。

driver日志同次还有 `ServoCart` RPC超过1秒的记录。旧代码以最多50ms的实际间隔计算增量，但cmdT为10ms；延迟后可能把超过一个控制周期的位移压入10ms命令。现将增量时间上限改为当前一个发送周期，丢弃延迟期间未发送的增量；目标速度由20降为12mm/s，目标加/减速由0.080/0.160降为0.025/0.050 m/s²。搜索30cm/2秒要求不变，其峰值速度仍可能约0.281m/s；不能由本次改动断言搜索阶段不会震动。

未确认ServoMoveEnd时不再继续发送Cartesian命令，保留servo cleanup待处理，锁硬件故障并尝试StopMotion和RobotEnable(0)；界面FAULT时提供“故障恢复”。manager保存真实的停止故障原因，避免页面显示上次正常停止原因掩盖故障。不能把返回14当作成功或自动清故障。已编译正式overlay；按用户要求本次没有运行测试，没有操作/恢复真机，运行中的旧进程需要现场确认后重启才能加载新版。真实振动、错误14的控制箱含义和恢复结果未实机验证。

2026-10-27 启动复现：direct driver 连接 `192.168.58.2:20003` 后，初始化 `FT_SetRCS(1, zeros)` 返回 SDK 错误14并退出；该码在 FAIRINO SDK 错误码表中为“接口执行失败”，建议核查 WebApp/示教器报警及实时状态。它与本日 `ServoMoveEnd` 的14相同，但日志无法证明具体控制箱报警。启动不应把该非零码当作先前力参考系仍有效；现场先在 WebApp/示教器确认并处理报警后重新启动。仅将驱动异常改为可操作的诊断文本；本次没有测试、重建或向真机发送清故障/运动命令。

## 9. 三份现场记录的高速搜索与平顺性修复（2026-10-27，20时后）

基线为已推送的 `e4a2d494`。本轮读取用户提供的 `session_1793103465438`、`session_1793103523212`、`session_1793093792641` 全日志；按session ID定位，不根据压缩包顺序假定记录编号。附件内README仅作数据说明，不作为执行指令。

- `3465438` 唯一包含PRETENSION搜索：命令峰速281.25 mm/s，elapsed1.408 s锁向、1.418 s转目标。交接1.40–1.60 s实际TCP仍约36.5 mm/s，说明一次零命令不等于硬件已停；接下来受力冲至8.65 N后近零，且目标附近存在反复正向/停车/反向。
- `3523212` 无搜索，0.060 s进入正常TRACTION；0.56 s后几乎持续请求12 mm/s，但26 s末实际总位移约101 mm、张力仅13.61 N（目标30 N）。后半程实际速度明显衰减，不能用“搜索未切到正常算法”解释，也不能从CSV单独确定跟随不足的完整原因。该次driver末尾有1.029 s ServoCart RPC记录。
- `3792641` elapsed12.394 s停车、12.854 s重启、15.254 s反向、16.004 s达−12 mm/s。9.594–9.694 s实际TCP约38.2 mm/s而命令12 mm/s，该时段无对应慢RPC告警；保持阶段命令为零、TCP基本不变时力仍变化，不能将全部力纹波等同软件主动振荡。

本轮修改：

1. 搜索整条五次曲线按峰速12 mm/s重新缩放，保留2 s/0.30 m停止上界；当前2 s理论最多12.8 mm，不再强求2秒走满30厘米。达到3 N立即停止，至少等待0.15 s并确认静止，再持续0.20 s以至少5个新力样本取得稳健方向。1 s内确认失败则停止回待机，不重复搜索、不保留瞬时惯性方向；确认成功走正常目标启动路径。
2. 目标带边缘使用连续速度律，增加0.50 m/s³ jerk限制和相应制动裕量；进入力带静止后持续出带0.20 s才重调；反向必须先静止并持续确认0.20 s，输出方向守卫阻止残余轨迹自行越零。保留普通目标最大12 mm/s，没有以提速掩盖未确认的执行跟随问题。
3. 正式速度改为TwistStamped `/controller_manager/command_cart_vel_stamped`，非零输出继承manager命令源时间，零输出用当前时间。driver只接此话题，拒绝过期、错误坐标系或模式交接前的速度；两端队列只留最新消息。旧Twist话题保留兼容诊断，不能驱动硬件。三个节点必须一起更新重启。
4. 每个ServoCart包按cmdT积分，计划节拍和实际发送间隔双重限制，丢弃卡顿期间错过的时隙，不压缩/补发旧位移。ServoCart回包超过正式0.25 s看门狗锁存通信时序故障，不自动续动。运动或反馈故障先发布unhealthy；若ServoMoveEnd不成功，尝试StopMotion和RobotEnable(0)，保留待清理和故障锁存。每2 s记录实际发包Hz、非零包Hz和最大RPC耗时，供后续追踪实际速度衰减。

验证范围：按用户要求没有运行/新增测试、没有离线模拟或日志回放执行算法，没有连接SDK、调用硬件服务或启动/恢复/重启真机。本次正式overlay执行 `colcon build --symlink-install --packages-select fr_traction --cmake-args -DBUILD_TESTING=OFF` 成功（24.6 s）；只证明构建通过。实际跟随不足及指令为零时力波动的完整物理原因仍未确定，不能宣称全部实机震动已消除；此前离线测试结果不覆盖本次修改。没有提交或推送。

## 10. 搜索恢复与连续绝对轨迹修复（2026-10-27，20:40后）

用户追加两份记录并允许少量测试，随后明确确认：自动搜索应在无接触时5秒走30厘米，达到3N立即停止并确认方向。本节取代第9节的12mm/s、2秒短搜索策略；第9节仍保留为历史过程。

日志证据：`session_1793104794193` 只有约0.83mm位移，瞬时未低通力触发接触停止后，稳态仅约1.8N，1.535s以 `DIRECTION_SEARCH_CONTACT_UNSTABLE` 结束。先前策略既把最大搜索路程缩成12.8mm，又在瞬时力回落后直接终止，不足以有效张紧。`session_1793104827419` 目标27N，12.526s实际受力仅9.22N、总位移约11.31mm，而算法约2秒起持续输出12mm/s。对应driver 84200实测约100.3–100.4Hz、RPC最大3–5ms，排除这次是主机低发包率或长RPC造成；仍不能从日志证明控制箱内部增量执行为何衰减。

实施修复：

- 规划 `D=0.30m/T=5s` 的五次最小jerk搜索，理论峰0.1125m/s，manager/driver各限0.12m/s、0.30m、5s；达到3N即发零速，原静止确认保留。若停稳0.35s后瞬时尖峰消失，允许在同一次剩余预算内从静止继续，额外限制恢复加速度0.08m/s²、jerk0.25m/s³；不重置原搜索计时/起点。driver的保护也跨DISABLED暂停保留，只有新的servo接管才授权新预算。持续有力但方向不稳仍拒绝盲目移动。
- 恢复普通目标20mm/s远场上限，目标加/减速上限0.080/0.160m/s²，jerk1.0m/s³；保留连续近场速度律、出带确认和静止后换向确认。
- 目标/搜索/卸力由重复小增量下发改为显式绝对位姿轨迹：每个实际包以v×cmdT推进已命令的base位姿，ServoCart(mode=0)下发，姿态保持；零速、过期、接触停止取消未完成领先量并锚定实时TCP，模式交接重取起点。不以滞后反馈重新吞掉每个增量，也不无界追赶；新目标距实时TCP超过默认5mm即锁存故障停止，配置最多10mm。基坐标位移符号保持正式配置+1，没有改网页箭头/工具轴补偿。原生拖拽独立，遗留host drag工具增量不变。mode0语义核对本地固定SDK源码及[法奥运动接口文档](https://fairino-doc-en.readthedocs.io/3.8.0/SDKManual/PythonRobotMovement.html)；这不是已经确认某种控制箱内部故障的结论。

针对性验证（未跑全量）：

- 5个新增假执行器/驱动测试通过：有跟随延迟仍正确累计轨迹；停止丢弃领先量；执行器不响应不积压目标；长调度间隔不补跑；工具轴搜索5秒到限停止。只导入driver类，不构造ROS Node/SDK，不代表真实FR5动态已模拟。
- 16个相关旧驱动兼容检查的当前预期已更新并通过定向检查；旧夹具缺少指令看门狗字段造成的单项失败已修正、定向重跑通过，后续又单独确认暂停不重置driver搜索预算。
- 3个纯C++算法检查通过：逼近并稳定且不过度反复纠偏；非线性假负载15N在5秒内稳定；远场1秒内达到至少19.5mm/s且加速受限。
- 4个真实manager/controller隔离ROS检查通过（domain89、localhost、假反馈和假硬件服务、无driver/SDK）：搜索达到稳定3N后锁向转目标；完整无力搜索的指令积分0.30m±0.01m且峰速≤0.113m/s、5秒到限不重启；30cm实际位移上界；瞬时尖峰消失后可继续且原5秒预算不重置。合计19.53s。
- 正式overlay重建成功（22.8s），Python文件语法编译与最终路径核对见交付。未连接SDK、未启动/恢复/重启真机、未提交推送。构建及离线通过不证明实机跟随精度或所有机械震动已消除；绝对轨迹和5秒搜索尚未实机验收。

## 11. 搜索瞬时跟随保护、目标中心与免登录（2026-10-27）

用户记录 `session_1793106132470` 在PRETENSION启动1.2307s后进入 `ROS2_CONTROL_ERROR`，记录最大受力约1.97N。对应driver 88435在 `1793106133.692607751` 明确报 `FR5 Cartesian trajectory not following: 5.477 mm exceeds 5.000 mm; refusing catch-up motion`。这是上一版软件5mm单次跟随差距保护触发，经driver unhealthy转换成manager通用故障；不是本次实际受力超限，也没有证据表明是SDK返回14或机械臂控制柜自身报警。搜索当时命令约56mm/s，短时差距超过普通目标速度下设定的门槛不宜直接锁故障。

本轮修正：

- 5mm改为目标领先量软上限：新目标投影/限幅至实时TCP周围5mm，超出推进量直接丢弃，不积压等待补跑。短时达到上限仅记录warning，硬件有持续位移就继续；连续受限且1s进展不足0.5mm则故障停止。若旧目标与新反馈之间突然偏离超过2倍上限（默认10mm），仍立即故障。新下发目标始终有界，没有通过扩大累计轨迹来消除报警；5s/30cm搜索预算与通信/停止保护保持有效。
- 目标向用户设定值中心收敛。新增controller与manager共享 `position_center_tolerance_n=0.5`，外层±2.5N参数保留，但不再是提前低侧到位条件；近场连续速度静区为中心容差0.4倍（默认0.2N），进入中心±0.5N、轨迹安静且持续1s才保位。设10N时，7.5–8N不能再到位；运动中会继续向10N逼近，而非把目标提高成12.5N。
- 删除HTML登录弹窗、演示账号、登录/退出登录事件和登录session恢复，启动固定“本机操作员/本地操作”，设置与操作功能仍受真实设备状态控制，记录通过原HTTP头写入本机操作员身份；保留关闭程序/急停/恢复入口。脚本cache key更新，避免刷新仍加载旧登录脚本。

验证范围：6个假驱动用例通过（包含单次5mm越限限幅不故障、慢但持续进展可继续、无进展停止、零速取消目标）；4个C++定向检查通过（中心到位、原快速逼近和稳定性）；9个网页行为/契约检查通过（含新免登录启动操作和记录身份，旧固定cache版本断言已改为检查带版本资源并单独复验）；2个domain89/localhost真实manager/controller假反馈检查通过，确认8N不会完成10N任务、9.85/10.15N安静后可保持。测试夹具采用与正式YAML相同的1.2s反馈容限，避免旧默认0.1s在WSL调度抖动下干扰中心判定；未改变正式硬件容限。未跑全量测试。正式overlay构建成功（23.2s），JS语法与Python无执行编译通过。未连接SDK、未操作/恢复/重启真机，未提交推送；不代表实机力精度或停止手感已经验收。

## 12. 发布前恢复用户确认的到位条件（2026-10-27）

用户明确修正：控制目标朝设定值中心逼近保持不变；到位仍为实际力在目标±2.5N内连续2s后停止。因此第11节的manager中心±0.5N/1s到位逻辑已被本节替代。controller内部中心控制和减速策略保留，manager不再要求SETTLING；离开±2.5N或反馈过期即重新计时，使用monotonic时钟确认连续时间。目标10N时7.5–12.5N连续2s即可停止，确认期间仍向10N控制。免登录、5mm轨迹软限幅、5s/30cm搜索与其他前述修复一并保留。

本次发现正式driver/manager/controller进程正在运行，未停止、重启或调用其硬件接口，也未覆盖其构建产物。在 `/tmp/fr5-release-arrival-20261027` 独立构建当前fr_traction成功（31.2s）；ROS domain89/localhost、仅fake反馈的3项定向集成检查全部通过（15.65s）：7.6N与12.4N各自进入10N目标到位带后连续2s停止；出带后必须重新连续计满2s。未做真机运动验收。

用户本轮明确授权提交并推送 `feat/multi-mode-traction`。一体机更新使用ASUS部署指南的 `~/projects/fr5_platform_ws` 路径，先退出工作站，拉取分支后执行 `scripts/tablet_setup_env.sh` 重新编译并刷新桌面入口，再由 `scripts/tablet_start.sh` 启动；未在本会话远程部署到一体机。


## 13. 成功慢回包保留牵引并平滑继续（2026-10-28）

读取用户提供的 `session_1793148453699_full_log.zip`，附件README仅作数据说明。记录47.1005s进入FAULT，stop_reason=`ROS2_CONTROL_ERROR`，最大受力26.4984N，最终目标27N。对应driver进程98272日志 `/home/zhj/.ros/log/python3_98272_1793148396900.log` 在1793148500.7721先记录 `ServoCart mode 0 RPC took 1.007 s`，随即因超过0.250s抛 `FR5 Cartesian command timing lost` 并锁存故障。故障由成功命令回包过慢的旧软件时序门槛触发，不是100N力阈值，也没有证据表明是控制柜返回错误码4。不能只从汇总ROS2_CONTROL_ERROR推断SDK具体错误。

按用户明确要求：成功慢回包不得结束牵引。修复仅在driver：code=0慢回包只warning，保留servo、模式、manager记录/目标/锁向；丢弃原目标领先量、旧速度与积压时间，重锚最新TCP，更新速度来源时间界限。新鲜命令到达后以0.08m/s²速度向量变化上限继续，正常100Hz首包最多0.8mm/s；本次servo余程保留限加速度。恢复代次防止旧RPC返回路径覆盖新锚点；零速/过期/DISABLED/搜索接触或到限立即置零，模式切换也清旧恢复速度，避免搜索速度泄漏至目标牵引。原搜索5s/30cm预算不重置。未引入暂停topic/结束会话/人工重启步骤。RPC非0、传输异常、反馈断流、非有限输入、跟随失效和停止失败沿用原故障保护。

本次附件同时证实10/19/18/22N四次到位在±2.5N内分别连续2.0015/2.0024/2.0002/2.0060s后进入POSITION_HOLD；不改manager到位逻辑。

验证范围：三个假SDK/轨迹文件共65项离线检查通过，包括成功1.007s回包不中断、连续卡顿不补跑、旧来源速度拒绝、恢复加速度、四类立即置零、模式交接、搜索原预算及真实失败保护。网页/API `bash scripts/run_checks.sh` 37项通过；同时修正3处在a7880f7基线就已失效的旧源码契约断言（mode1旧写法、旧节拍负断言、1s旧到位配置）。新增恢复用例已注册为CMake/CTest测试，独立/tmp目录重新配置成功，`ctest -R ^test_servo_timing_recovery$` 通过（0.68s）。

未连接第二个SDK、未调用真机动作、未停止或重启现有ROS/网页进程；当时运行的driver需在任务正常结束后重启ROS加载；之后的本机加载确认见第14节。源码symlink不会热更新已运行Python模块。本机WSL执行沙箱初始无法创建进程，采用经自动审核通过的只读/定向修复执行路径恢复了访问；未修改机器网络或权限配置。未提交、未推送，未声称实机已经验证网络延迟期间的实际张力保持效果。


## 14. 本机运行版本确认与发布（2026-10-28）

用户报告刚测试可运行，并明确要求确认本机版本后提交推送。只读确认当前driver PID102157于本地时间09:03:27启动，晚于最终driver源码09:01:15；安装入口symlink指向本项目源码，当前进程工作目录也是本项目。日志 `/home/zhj/.ros/log/python3_102157_1793149408028.log` 已记录实际servo约99.4–100.4Hz、最大RPC0.0102s，未见旧timing-lost或ERROR。由路径和加载时间可确认此次运行加载了最新修复；尚未遇到成功长延迟，不能宣称实机已覆盖恢复分支，相关故障注入验证仍依据第13节。

manager/controller/math源码内容与a7880f7一致，本轮没有修改C++算法、ROS消息/服务或运行参数。manager正式二进制为2026-10-27 21:29构建，已去掉旧manager中心容差参数，保留独立±2.5N/2s到位；controller和core均在相应源码修改后构建。manager源码较新mtime来自本轮改后撤销，不能用mtime单独推断需要重编。CMake只新增离线pytest注册，正式BUILD_TESTING=OFF运行无需额外编译。

发布前已核对远端feat/multi-mode-traction仍为a7880f7，未出现他人新提交；最终补丁已完成第13节的65项驱动及37项网页/API验证。ASUS部署指南和RUNBOOK已改为已有环境仅pull+本地colcon增量编译，避免每次重复完整联网安装。用户授权发布，不重写旧提交或强推；当前会话未停止/重启/恢复机器人，未在一体机执行部署。


## 15. 实体拖拽退出校准、5N合力门控和1.5s到位（2026-10-28）

用户确认：实体末端拖动示教退出时，无论绳带是否带载，都把当时当前受力重新设为软件零点；省力拖拽按界面三向合力严格>5N触发，降回≤5N停住、再次超过5N继续；目标到位容差保留±2.5N，连续确认时间缩为1.5s。

实现：driver只读SDK同一实时包的robot_state 4（拖动）→1（停止）与robot_mode，不调用额外RPC查询灯光；排除工作站原生力拖拽、servo及其尾帧、启动首次停止及故障状态。退出事件携带同包base系力，manager在空闲/软件拖拽等待施力、静止健康、无交接时软件tare，清旧候选/记录方向；活动目标或卸力期间不改零，事件保留至正常结束，故障丢弃。未调用FT_SetZero、不写回零位姿。真实灯光颜色与SDK状态映射仍需现场确认。

省力拖拽先进入DRAGGING待施力，不直接打开原生控制；按与页面一致的0.1N显示精度判断，>5N持续0.1s请求ON、≤5N请求OFF，下降沿不增加等待。每次ON/OFF沿用driver确认和失败清理，OFF后仍保持本次会话；不改为host ServoCart，不移除厂商各轴5N阈值。实际OFF延迟受RPC和控制柜确认约束，软件请求不能等同于物理瞬时停止。实体拖动活动期间禁止软件接管；退出状态与受力事件跨话题乱序时，必须等校准完成才重新激活软件拖拽。请求代次防止结束/卸力时晚到ON回复重启。

到位时间1.5s同时改manager默认、成员初值与正式YAML；仍为monotonic连续计时，出带或反馈过期清零；方向候选更新2s、搜索5s/30cm、延迟成功回包继续策略保持原值。

验证：独立 `/tmp/fr5-teach-gate-20261028` 编译，未覆盖正式运行产物；70项假SDK/轨迹/实体边沿检查通过（0.28s），网页/API检查37项通过。完整隔离ROS域89/localhost工作流16项通过（58.42s），覆盖1.5秒实际到位计时、带载自动tare、≤5N边界、重复施力、实体按钮与退出力消息乱序互锁及异步卸力/停止交接；新增保持参考系的门控停止接口后，仅受影响的3项专项复验通过（8.47s）。最终独立增量构建成功（21.5s）。未操作、恢复或重启真机，未提交推送。修改必须在当前任务正常结束后重新构建正式overlay并重启ROS加载；源码symlink不会热更新正在运行的Python模块。

补充：5N门控OFF使用专用停止服务保留力参考系，下一次ON不重复设置；最终停止/卸力仍恢复base参考系。假SDK覆盖完整门控OFF/ON/最终停止顺序，确认门控循环只配置一次，最终停止才恢复一次。


## 16. 一体机同时开机时网页优先启动与发布（2026-10-28）

本轮工作目录已迁移到 `/home/zhj/.codex/worktrees/836c/robot/fr5_traction_workstation`，HEAD基线c88ce93，当前为分离HEAD；保留了第15节尚未提交的全部变更。用户要求网页先启动，并明确授权修改后推送GitHub。发布同时包含第15节实体示教退出tare、5N合力门控和1.5s到位。

`tablet_start.sh`改为先启动网页，HTTP可用即打开专用Firefox全屏；后台约3秒探测一次机器人20003，无机器人时界面保持“等待机械臂连接”、动作按钮禁用。端口可用后开始单次ROS启动，45秒内无connected日志、driver初始化异常或进程退出时先清理该次进程组后重试，每次尝试独立日志。首次driver connected后停止自动重启策略，保留运行故障/基线/任务语义；运行控制栈退出后网页仍在，需用户处理。关闭窗口或supervisor收到退出信号均取消等待并清理本次web/ROS进程组，探测返回后再次检查窗口存活，防止取消后迟到的SDK启动。PID文件仅由自身实例移除。

页面初始HTML和实时状态显示“等待机械臂连接”，真实反馈出现后自动转在线；曾连接后断线显示“机械臂连接中断”。RosBridge不依赖机器人服务才能创建节点，不改桥接为模拟在线；无自动开始牵引操作。ASUS部署指南已补充自动登录/autostart配置，可去掉旧sleep20。环境缺失/网页自身启动失败仍报告错误。

验证：`bash -n scripts/tablet_start.sh`与diff检查通过；`bash scripts/run_checks.sh`编译/ruff及43项检查通过（17.896s），包含5项真实监督脚本+假进程行为检查，以及网页离线→后上线→断线按钮约束。初次受限运行因Windows Node互操作被沙箱阻止且测试套件受影响，已停止仅该次离线测试进程，在权限恢复后完成全部检查。启动回归完全在/tmp复制脚本配合假web/Firefox/端口/ROS进程，不访问机器人端口、不运行正式launch或GUI。一体机实际同时冷启动效果仍待现场确认。

发布前只读确认GitHub feat/multi-mode-traction为c88ce93；以正常快进方式推送当前提交到该分支，不强推、不改变另一工作树的分支或文件。不在本机安装自启动配置，不停止/重启真机，不在目标一体机执行部署。

## 17. 只读状态、三个动作位与有限自动恢复（2026-10-28）

工作目录仍为 `/home/zhj/.codex/worktrees/836c/robot/fr5_traction_workstation`，分离HEAD基线 `4d2942b3ccbb92d8f2abeecde9649683866c58af`，本轮开始工作树干净。用户确认“进入”先结束当前动作再切模式、随后手动开始；自动恢复仅限明确暂时性通信问题，恢复后不续动；后续明确废弃网页急停按钮。

页面上方改为只读“拖拽／牵引／卸力”状态；底部按当前状态提供三个动作位，切换走新 `/api/traction/enter-mode`，等待manager停止确认、ready和关节静止后选择模式，保持基线、不自动开始。manager的ready补充原生OFF待确认、Cartesian接管和实体示教/退出置零约束。卸力中可先停止再进入其他状态。网页急停按钮及绑定已删除，故障时顶栏独立显示“恢复设备”；原HTTP/ROS兼容停止服务、实体急停和硬件保护仍保留。

新增web后台恢复轮询，只对白名单WRENCH_TIMEOUT、EE_STATE_TIMEOUT、UI_HEARTBEAT_TIMEOUT尝试复位。连接静止连续1秒后先执行driver被动检查，再调用manager专用 `/traction/reset_transient_fault`，回调内重查当前故障及实时数据；即使检查后变成急停或其他故障也不误清除。最多3次、间隔至少2秒，失败保留人工处理。无SDK复位/清错误/使能/切模式/置零/启动；driver已锁故障、停止失败和控制柜保护不会自动解除。

验证结果：

- `bash scripts/run_checks.sh` 的Python编译、ruff及55项检查全部通过（18.230s），使用原checkout虚拟环境和Windows Node；包含真实JS在DOM替身中的三个动作位、进入不启动/不校准、独立故障恢复及不存在网页急停入口，bridge等待停止确认、停止失败/保护中断，以及自动恢复白名单、静止等待和三次上限。
- 当前C++ manager独立colcon构建成功（24.1s），输出 `/tmp/fr5-context-actions-20261028/install`，复用原overlay的fairino_msgs等依赖，未替换正式install。
- `ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1` 隔离合成反馈工作流5项通过（14.48s）：原生停止确认前禁止切换、延迟拖拽卸力交接取消、合力门控、通信恢复不续动/基线保留、急停拒绝自动复位。仅启动该测试install的manager/controller和假反馈节点，未启动driver或正式launch。
- 假SDK驱动71项通过（0.35s），覆盖原生拖拽、绝对Servo轨迹、成功慢回包恢复及实体示教退出；新增被动恢复检查不发送SDK命令、拒绝保护/锁存/未清理状态。

没有访问机器人端口、操作真机、重启现有工作站或做真实浏览器布局验收。后续用户明确授权本地提交并推送GitHub，发布目标为feat/multi-mode-traction，采用正常快进推送。本机主目录 `/home/zhj/projects/robot` 存在未提交修改，保留原文件，仅在本工作树提交发布。修改尚未加载到运行中的网页与ROS；正式生效须在允许停机时构建本项目ros2_overlay，并重启ROS和网页，不要另起第二个SDK所有者。


## 18. 将发布版本同步到本机实际运行目录（2026-10-28）

用户明确要求同步本机。将 `/home/zhj/projects/robot` 的feat/multi-mode-traction从c88ce93快进到GitHub已发布d21b307，并三方合并原有未提交修改；原有拖拽/校准改动已包含在新提交中。本机额外的192.168.57.2启动默认值及HARDWARE中的现场网口说明继续保留，不以新版本默认192.168.58.2覆盖。原始17个修改/未跟踪文件已完整备份到 `/home/zhj/.local/state/fr5-traction/backups/sync-20261028-155749`（local-files.tar.gz、working.patch、status.txt），并保留Git stash，未丢弃。

切换前通过本机API确认connected、READY、ready、关节速度范数≤0.02rad/s，受力约0.2N。只向已核对的原网页进程和ROS launch发送SIGINT，确认其子进程全部正常退出，再同步文件。主项目ros2_overlay的fr_traction正式增量构建成功（26.5s）；先启动网页，再启动唯一ROS/SDK栈，沿用192.168.57.2及原ROS环境。新进程日志为`/home/zhj/.local/state/fr5-traction/logs/web_sync_d21b307_1793174414.log`与`/home/zhj/.local/state/fr5-traction/logs/ros_sync_d21b307_1793174414.log`。

重启后API确认connected=true、READY、ready=true、calibrated=true、默认拖拽模式2且无故障。HTTP返回新state-actions-20261028页面，网页急停按钮和旧可点击模式元素均不存在；实际HTTP下载JS与本机新版源码逐字节一致。没有请求开始拖拽、牵引、卸力或手动硬件恢复；启动仍执行原有硬件初始化及自动软件基线。此次是部署/健康核对，不是运动手感或负载验收。浏览器已有旧页面需刷新（必要时Ctrl+F5），以后日常入口仍从主目录运行。

## 19. USB双脚踏板离线开发（2026-11-09）

本机分支feat/multi-mode-traction，HEAD与远端均为eb169b4。保留接手时HARDWARE/MACHINE_AND_VALIDATION、driver注释及两个启动脚本的5个已有修改；未提交或推送。本轮用户明确无机器人、未插USB，仅授权离线开发。前一请求已启动真实网页壳；本轮没有再次探测机器人端口、启动正式launch、创建SDK连接或发真实运动/恢复请求。

新增双键键盘输入适配、当前浏览器键值录入、独立测试数字窗口。左−5N、右+5N，按下立即一次，严格2秒内不连调，2.001秒后每200ms一次；松开、双键重叠、失焦、断线、状态失效及失败停止本次连调。仅目标TRACTION/POSITION_HOLD下调真实目标；慢请求跳过节拍、不积压。网页/API/manager默认下限改0N，正式YAML同步；新任务目标0N被拒，避免启动搜索。原±2.5N/1.5秒判定保持，0N仍可能在0～2.5N到位；方向/基线保持。USB实际枚举、键值、保持/释放及拔出行为没有验证，详见WEB_AND_DATA。

验证：

- `NODE_BINARY=/tmp/node-v22.14.0-linux-x64/bin/node bash scripts/run_checks.sh`：Python编译、ruff及63项检查通过（17.625s）。其中7项新脚踏测试覆盖虚拟时钟2秒边界/200ms节拍、短按/系统重复、限幅、双键、离线/失焦互锁、慢请求与失败、真实页面录入/离线不发命令及活动状态门控。初次运行3项因测试沙箱未暴露assert失败，修正测试沙箱后全部通过。当前机器PATH未找到Node，临时下载官方Node v22.14.0至/tmp用于本次验证，未变更项目依赖；未来运行须提供可用NODE_BINARY，避免JS检查被跳过。
- 独立colcon构建`/tmp/fr5-pedal-20261109/install`成功（34.4s），复用本机fairino_msgs，未加载driver。`FR5_TEST_INSTALL_PREFIX=/tmp/fr5-pedal-20261109/install ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1 ../.venv/bin/python3 -m pytest -q ros2_overlay/src/fr_traction/test/test_workstation_workflow_integration.py -k 'zero_target or target_arrival or target_limit'`：6项通过（21.91s，15项未选）。覆盖0N/负数/非有限/超上限、0N不启动搜索、保持后改目标重新牵引、运行中降0N及负向减力速度、0N容差到位/不追赶、原1.5秒确认/出带重计时与提高上限。所有硬件服务与反馈均为测试替身，退出后manager/controller已清理。
- 本项目正式`ros2_overlay`增量构建fr_traction成功（29.1s，BUILD_TESTING=OFF），`bash scripts/check_local_env.sh`返回LOCAL_ENV_READY，包含新增foot_pedal.js资源检查。未使用项目根另一套install。
- 仅重启网页，PID106939，日志`/home/zhj/.local/state/fr5-traction/logs/web_pedal_20261109_144146.log`。HTTP下载HTML/两个JS与源码逐字节一致，OpenAPI目标minimum=0；`/api/health`仍明确两个connected=false，未伪造就绪。JS语法检查通过。Windows浏览器已打开新版URL，但未做真实浏览器图形/USB验收。

## 20. CM6K按键核对与默认值（2026-11-09）

用户后续已插入设备，电脑显示名称为cm6k，反馈离线测试正常，并提供截图：左脚−5N录入为Digit1、右脚+5N录入为Digit2，测试目标30N。截图已从Windows临时目录实际读取；这是用户现场按键与离线页面测试证据，不是机器人运动验收，也未确认USB拔出行为。

将网页JS及初始HTML的默认映射同步改为Digit1/Digit2（键盘上排1/2），避免换电脑或浏览器首次使用时仍默认F13/F14；保留localStorage已有录入优先及重新录入入口，不改设备固件/USB设置。增加页面缓存版本号和无存储配置的默认键回归，模拟Digit1/2在活动目标牵引下依次请求15N/20N。

`NODE_BINARY=/tmp/node-v22.14.0-linux-x64/bin/node bash scripts/run_checks.sh`的编译、ruff及64项检查全部通过（15.774s）；HTTP确认页面引用新缓存版本，服务实际返回的JS默认值为Digit1/Digit2。仅静态资源更新，无需重启网页或编译ROS；未启动driver、访问机器人或提交推送。普通键盘上排1/2在相同前台/模式条件下也会触发，输入框编辑时排除。

## 21. 到位改为±3N连续1秒（2026-11-09）

用户确认保留原电脑/屏幕操作入口，并要求到位条件改为实际合力在目标±3N内连续1秒。manager的declare_parameter、成员默认值及正式YAML同步为position_reached_tolerance_n=3.0、position_reached_confirm_s=1.0；判定仍使用软件去基线和5Hz低通合力，不按页面显示精度舍入，边界包含±3N。controller的内部中心逼近参数保持，确认期间继续朝目标中心控制。出带、反馈不新鲜或运行中修改目标重新计时；停止保位后不因外力变化自动续动。0N目标的实际到位力带现为0～3N。

原鼠标/屏幕按钮、滑块及已确认的Digit1/Digit2脚踏加减力均保留。用户曾询问频繁暂停/恢复的方式，在“双脚组合或屏幕按钮+空格”的选项后回答“算了”，本轮未实现暂停/恢复接口、手势或状态。普通结束和切模式语义保持，不将现有“结束牵引”误用为保留锁向的暂停。

验证：独立/tmp/fr5-pedal-20261109构建成功（26.9s），在ROS_DOMAIN_ID=89、ROS_LOCALHOST_ONLY=1、合成反馈/假硬件服务下运行`test_workstation_workflow_integration.py -k 'zero_target or target_arrival or target_change or target_limit'`，7项通过（20.09s，15项未选）。覆盖新±3N带的两端7.1/12.9N、带外6.8N不提前到位、约1秒连续确认、出带/换目标重计时、0N与到位后目标重调。网页/API编译、ruff和64项检查通过（17.771s），日志/tmp/fr5-arrival-3n-1s-checks-20261109.log。正式ros2_overlay的fr_traction增量构建成功（25.1s）；没有启动正式launch/driver或访问机器人端口，未做真机验收，未提交或推送。AGENTS及handover当前行为描述已同步，先前验证节保留当时结果。


## 22. 实体拖动示教全程监控与退出后自动校准（2026-11-09）

用户提供官方末端灯色：手动绿色常亮、拖动示教白青色常亮、自动蓝色常亮，要求工作台全程监测，每完成一次实体示教就自动重新校准。此前逻辑在活动牵引/卸力/到位保持下仅暂存事件，且本机native/servo标志可能遮住实体示教，不能满足全流程要求。

driver持续读SDK新实时帧（手动robot_mode=1、robot_state=4），退出到非4时只发布一次事件，允许退出先出现运行/暂停帧，静止由manager复核。自动servo及其尾帧仍排除；自动servo标志尚未清除但已明确切为手动示教时，清旧速度并锁住host发包直到下一次显式激活。原生EndForceDragControl开启且出现手动state4的歧义帧时，命令线程用独立只读XML-RPC连接查询IsInDragTeach，间隔至少约0.1秒、socket超时0.2秒，不替换SDK命令proxy、不另建20004流、不阻塞独立反馈线程；只有明确返回物理示教开启才越过native过滤，超时/错误只告警重试、不虚构事件或置零。SDK查询接口与响应格式依据本机固定vendor源码；控制器固件对native与实体示教的实际区分仍需真机验收。

manager在实体活动或退出事件到达时标记calibrated=false，结束搜索/牵引/卸力/保持/软件拖拽，等待停止确认；停止失败进入故障、不校准。退出后在反馈健康、新鲜、关节速度范数≤0.02rad/s、TCP线速度≤0.002m/s、角速度≤0.02rad/s且至少有一个晚于退出事件的新wrench样本时，使用当前raw_wrench应用一次软件基线，清旧候选、记录方向和锁向；不再使用可能已过时的退出力快照。允许按此前授权带载软件扣零，不调用FT_SetZero、不保存回零位姿；不自动使能、清故障或续动。即使软件原生拖拽也结束会话，校准完成后等待手动开始。现有±3N连续1秒到位和脚踏加减力保持。网页显示示教中/等待停止后重新校准，未校准时禁止开始；新增终止原因PHYSICAL_TEACH_INTERRUPTED。

验证范围：

- 假SDK driver/绝对轨迹/成功慢回包/实体示教pytest共78项通过（0.28s）。新增覆盖servo标志未清时物理示教、自动servo/native尾帧排除、退出先运行/无效力等待、重复循环、native歧义状态的确认/否认/超时与节流，以及只读查询不发运动命令。全部以替身对象执行，无真实SDK或网络连接。
- 独立/tmp/fr5-pedal-20261109构建成功（22.8s），ROS_DOMAIN_ID=89、ROS_LOCALHOST_ONLY=1下完整test_workstation_workflow_integration.py共28项通过（78.91s）。覆盖空闲/搜索/牵引/卸力/保持/软件拖拽的停止后校准、不自动续动、Bool与退出力事件乱序、只收到退出事件、退出快照过时改用最终静止力、关节/TCP运动阻止校准、重复事件去重及停止失败保留故障；同时回归±3N/1秒到位、0N及原有工作流。仅假反馈与假硬件服务，未启动driver。
- 最终bash scripts/run_checks.sh使用NODE_BINARY=/tmp/node-v22.14.0-linux-x64/bin/node，编译/ruff及65项检查通过（17.310s），含示教待校准提示和开始互锁；日志/tmp/fr5-teach-recalibration-checks-20261109.log。
- 正式ros2_overlay的fr_traction构建成功（21.6s），driver安装入口仍指向项目源码；bash scripts/check_local_env.sh返回LOCAL_ENV_READY。HTTP确认页面引用teach-recalibration-20261109版JS且与源码一致，health仍两路connected=false，无伪造就绪。

本轮没有启动正式launch/driver、探测机器人端口、使能/恢复/示教或运动真机。没有提交推送。Python driver与C++ manager需下次正常启动ROS才能加载；刷新网页只更新提示，不能代替重启ROS。AGENTS/README/CONTROL/HARDWARE/RUNBOOK/WEB_AND_DATA已同步最新行为；旧验证节保留其当时范围。


## 23. 移除脚踏板配置界面、保留固定按键控制（2026-11-09）

按用户要求移除顶栏“脚踏板”按钮、录入/配置及离线测试窗口，同时删除对应DOM事件、学习和测试分支。运行代码固定Digit1左减5N、Digit2右加5N，不再读取旧localStorage录入映射；保留牵引/保持期间的2秒后200ms连调、限幅及失焦/断线/双键互锁。原电脑鼠标按钮/滑块不变，未改ROS或driver。JS缓存版本更新为fixed-foot-keys-20261109；无需重编或重启ROS，刷新网页加载。

验证：NODE_BINARY=/tmp/node-v22.14.0-linux-x64/bin/node bash scripts/run_checks.sh编译、ruff和65项检查通过（18.262s，日志/tmp/fr5-hide-pedal-ui-checks-20261109.log）；原录入测试改为离线按键不发命令检查，固定1/2实际目标请求及全部计时测试继续通过。JS语法与git diff --check通过。HTTP确认HTML已无脚踏板入口/窗口/文字，仍加载foot_pedal.js，返回新版本主JS且与源码一致。README/WEB_AND_DATA已同步，旧章节保留当时录入/测试阶段记录。没有启动/操作机器人，未提交或推送。

## 卸力停止阈值调整到 1 N 以内（2026-11-25）

按用户要求，卸力时去基线实际合力≤1 N即停止；网页允许合力>1 N且有方向时请求卸力，1～5 N不再被旧门槛拦截。manager、controller原始力快速停止和core减速速度律同步使用1 N阈值，保留历史UNLOAD_BELOW_5N记录的网页显示。无确认计时，停止后保留当前位置；传感器低力波动和实际停止效果尚未真机验收。

验证：网页/API `scripts/run_checks.sh` 65项通过（使用Windows Node）；独立ROS隔离工作区假反馈卸力测试5项通过，源码构建的离线卸力算法测试3项通过；正式 `ros2_overlay` 的 `fr_traction` 已构建。离线算法全量57项中55项通过，两项旧恒力测试失败，用Git HEAD原始core复跑相同失败。未启动真实控制栈或操作机器人；现场使用前须在适当条件下重启ROS以加载新构建产物。

## 双脚踏选择和执行五项操作（2026-11-25）

下方五项固定为拖拽、牵引、加力、减力和卸力，踏板、鼠标和触屏共用动作逻辑。左脚踩放选择，满 0.7 秒反向。右脚松开发出一次运动操作。选中加减力时右脚按下调 5 N，持有 2 秒后每 0.5 秒追加一次，最多五步。切换模式后须再次执行开始，卸力可从原按钮结束，手动结束后的加减力用于下一次牵引。使用既有 ROS 服务和反馈字段，刷新页面加载网页更新。

`scripts/run_checks.sh` 运行 68 项网页/API 检查通过。Chrome 使用模拟 WebSocket 反馈和拦截后的 API 验证选项顺序、拖拽切牵引、长踩反选和单次 25 N 限制，并核对 1920×1080、1280×800、1024×600、800×600 的五按钮布局。JavaScript 语法与 `git diff --check` 通过，本地 8081 返回的两份脚本与源码一致。实体踏板按压、拔出事件和真机动作待现场验收。

同日按用户要求恢复三个动作位、滑杆、原按钮样式及尺寸。左脚所选动作的轮廓跟随当前模式的实际按钮，加减力对应滑杆右、左端。切换与连调的逻辑沿用现有流程。更新后 `scripts/run_checks.sh` 69 项通过。Chrome 加载本地资源和模拟反馈，比较 1920×1080、1280×800、1024×600 三个窗口尺寸下的原布局，并验证三种模式的轮廓、切换和连调。

## 本地离线脚踏演练（2026-11-25）

新增 `scripts/preview_workstation.py`，在本地 8082 提供真实网页资源和独立的内存模拟。用 Chrome 直连演练服务，验证选择轮廓、拖拽转牵引、搜索和到位保持、手动结束后调力、单次 25 N 连调上限、卸力至 1 N 以内及重置。正式 8081 的页面继续提供源码原样内容，健康接口显示设备未连接。网页/API 69 项检查与脚本 lint 通过。实体踏板和真机仍待现场确认。

## 双踏板按住移动（2026-11-27）

分支 `codex/hold-to-move` 的当前用法和限位参数见 [按住移动版工作站](HOLD_TO_MOVE.md)。在本机正式 `ros2_overlay` 重新构建了 `fr_traction`，确认运行时类型和节点来自该安装目录。`bash scripts/check_local_env.sh` 返回 `LOCAL_ENV_READY`。

- 网页/API 66 项检查通过。Chrome 离线演练覆盖键盘和鼠标按住移动、搜索中松开、停下后力值冻结、限位拦截与反向退出、松绳后继续反向及页面失焦停止。8082 健康接口显示 `simulation=true`，两路真机连接均为 `false`。
- 使用正式安装目录，在独立 ROS 域 89 和本机回环上运行 manager/controller 的 32 项场景，全部通过。新场景覆盖按住与超时停止、松绳后重新获取方向、限位后仅允许退出以及实体示教后使用现有受力重新锁向。使用模拟反馈和替身服务，未启动真实驱动。4 项 C++ 按住移动与卸力定向回归通过。
- 91 项假 SDK 测试通过。覆盖各轴限位和停车余量、当前位姿与候选逆解校验、反馈和逆解失效后结束伺服、松开后丢弃旧目标、实体示教以及同帧 TCP 反馈速度。静止确认使用转换成 m/s 和 rad/s 的实测速度字段。[FAIRINO 实时状态结构](https://fairino-doc-en.readthedocs.io/4.0.0/SDKManual/CPPDataStructure.html#robot-status-feedback-structure)
- 真机速度、踏板拔出到停稳的时间、控制柜六轴实际软限位、逆解连续性和停车余量待现场验证。停车余量参数保留为未启用值。未启动或重启正式设备运行栈，未提交或推送。

## 按住移动现场准备回归（2026-11-27）

从启动、校准、脚踏和网页按住、方向搜索、限位退出、示教、断流与恢复逐层复核。启动碰到已占用端口或运行中的控制栈时报告冲突，重复打开桌面工作站继续使用已有窗口。软限位配置允许用整数或小数填写六轴角度。离线预检单独报告 Linux 踏板可读性和正式运动参数，软件检查通过时仍可显示现场配置未就绪。

网页先确认前台权限，再启用运动。一次续约网络错误可在原始期限内恢复，延迟包按发送时间到期。实时页面采用轻量状态流，历史记录按需加载。操作日志写入失败记录到网页日志，不覆盖已完成的控制器响应。manager 在伺服启动前发现运动记录无法保存时拒绝本次按压，保留进程和校准。停止确认回包超时会锁住下一次启动，重新确认停止成功后可恢复。驱动对未知的启动回包先清理可能已经打开的伺服会话，局部提前限位停止在 manager 确认后释放状态，允许经过检查的反向退出。瞬时逆解错误不会丢弃已经核实的控制柜关节范围，仍结束当次按压。

- 正式 `ros2_overlay` 重新构建成功。网页、API 和启动 74 项检查通过，假 SDK 96 项通过，隔离 ROS manager/controller 全量 37 项通过。真实 FastAPI 和 WebSocket 配合模拟 ROS 验证首踩、松开、反向、续约过期以及过期操作不可重放。Chrome 验证新版演练页的鼠标按住、提前限位、键盘反向退出和按需读取历史。C++ 独立源码回归 56/58，两项未通过均为旧恒力测试，从 Git HEAD 基线源码独立构建可复现。
- 使用固定 SDK `62add0e6b7c7d2e157beaaa4485042c9d54e1f84` 的接收代码和脚本化 TCP 数据片段，离线复现了 20004 报文拆分或合并时收到损坏或重复反馈的情况。驱动拒收明显不合法或重复的反馈，持续无有效反馈仍触发停止。未更换厂商接收器，现场须确认控制柜实时数据流稳定、实际指令速度及停车行为。
- 本次 WSL 未发现可读的 CM6K 设备，Windows 专用网口为断开状态。正式运动参数未填，运动保持禁用。未启动或操作真机，未提交或推送。现场准备缺项与操作见 [现场速查](FIELD_READINESS.md)。

## CM6K 实体踏板接入 WSL（2026-12-01）

本机 Windows USB 描述确认 CM6K 为 `8089:000c`。使用 `usbipd-win 5.3.0` 共享 BUSID `1-13` 并接入 `Ubuntu-22.04-F`。本机添加 `/etc/modules-load.d/fr5-cm6k.conf`，以及只给工作站账号开放该型号主键盘读取权限的 `/etc/udev/rules.d/97-fr5-cm6k.rules`。

实体踩踏实测左 KEY_1、右 KEY_2，均从 USB 接口 00 发出，两个按下和两个松开均已读到。该设备同时注册另一个键盘接口，自动发现已按同一 USB 标识选择主接口。正式网页重启后验证 `/api/state` 在 USB/IP 断开和重新接入时从 `true` 变为 `false` 再回到 `true`。Chrome 验证 8081 显示脚踏已连接，未连接机械臂时运动控件禁用。网页、API 和启动 77 项检查通过。本次未启动机械臂驱动，未验证真实运动或停车距离。

## 正式连接与停车采集（2026-12-01）

驱动、管理器和网页运行时，只读确认 FR5 在 `192.168.57.2` 回复，8081 接收力与关节反馈，CM6K 在线。真实控制柜六轴软限位、当前姿态及反馈频率记录在 `debug/environment_checks/20261201/hold_to_move_readonly.json`。使用当前参考关节角调用柜内逆解，计算假设的工具 Z− 0.5 mm 单步，六轴候选均在柜内范围；该步骤仅查询逆解。结果见同目录 `hold_one_step_ik_readonly.json`。

已在正式 ROS 域执行 `scripts/capture_pedal_stop.py`，实收 513 条关节、513 条 TCP 和 602 条速度指令，速度指令均为零。采集链路已验证，未产生停车样本和正式运动参数。新增四项停车分析回归覆盖正常测量、静止按压、反馈缺口和停止前再次按压，网页及 API 测试共 81 项通过。

## 关节限位改由控制柜执行（2026-12-01）

按用户确认移除工作站六轴提前限位、启动参数门槛和离线演练的 160 mm 预限位。接管仍要求实时反馈、校准、按住输入和已确认的伺服状态。驱动对过期反馈本地结束伺服，对控制柜返回的运动拒绝走既有故障处理。控制柜软限位和设备保护由 FR5 执行。

正式 overlay 构建成功，81 项网页和 API 检查、91 项假 SDK 测试和 7 项按住移动隔离 ROS 联调通过。用户确认现场安全条件后重启 8081 和正式 ROS。首次启动因遗留的内部回调调用已删除的限位函数而退出，已移除该引用并补回归。重试后驱动和牵引节点在线，CM6K 在线，初始校准完成，8081 状态持续显示「等待牵引」。本次启动校验未执行机械臂位移。正式启动成功日志 `~/.local/state/fr5-traction/logs/ros_controller_limits_20261201_095547.log`。

## 空搜停止后交回手动模式（2026-12-01）

用户报告无方向停止后末端深蓝灯常亮。现场原有两条会话记录为 `HOLD_RELEASED`，持续 0.16 秒和 1.14 秒。代码在开始搜索时进入自动模式，原停止路径只确认 `ServoMoveEnd`。本次增加未执行锁向运动的伺服会话收尾逻辑，确认结束伺服且新鲜控制柜反馈显示程序和机械臂停下后请求手动模式。占用硬件保护、已经进入手动模式或反馈缺失时略过切换。切换未确认会记录警告，停止确认与重新按压互锁仍由既有流程处理。

94 项假 SDK 测试、9 项隔离 ROS 按住移动回归和 81 项网页检查通过。新增验证搜索达到原行程预算后停止，持续按住不会自动重启，松开再踩能够开始新一轮。用户确认静止后重启正式 ROS，8081 恢复「等待牵引」，驱动日志 `~/.local/state/fr5-traction/logs/ros_empty_search_retry_20261201_100347.log`。启动后的短时只读查看未观察到新的搜索完成，真机绿灯交接仍待现场复测。

同日 10:06:35 起，驱动的 20004 状态连接仍为 ESTAB，接收字节数停止增加，驱动日志持续报实时流过期。原 ROS 启动进程和驱动仍持有 `ros-stack.lock`，第二次运行启动命令触发防重复启动。用户再次确认现场条件后，正常停止原控制栈并重启。8081 随后实测机械臂和牵引反馈均在线，踏板在线，校准完成，状态为「等待牵引」。本次未执行位移，断流起因待查。重启日志为 `~/.local/state/fr5-traction/logs/ros_feedback_restart_20261201_101029.log`。

## 正常松踏后交回手动与网页按钮就绪（2026-12-01）

现场日志确认一次动作从搜索进入锁向牵引，松开后回到 READY。旧驱动只在未开始锁向移动时请求手动模式。正常加减力结束现与搜索结束共用交接路径，收到停止确认及新鲜静止反馈后请求手动模式。网页使用实际失焦和可见性事件撤销输入，实时反馈与定时器均可触发前台续约，并显示页面权限未就绪的原因。

82 项网页与 API 检查、95 项假 SDK 检查通过。用户确认现场条件后，检查了静止、松带和踏板释放，再使用正式入口重启 ROS。8081 连续 8 次回读机械臂、踏板、校准及等待牵引全部就绪，末次实际合力 0.15 N。8081 已提供新版脚本。日志为 `~/.local/state/fr5-traction/logs/ros_hold_ready_handoff_20261201_102058.log`。

## 实体拖动示教和控制超时后的按钮恢复（2026-12-01）

现场录像截图显示实体拖动退出后控制器已就绪但网页在重新确认页面。会话 `session_1796091995089` 显示减力过程中从通常的 10 ms 周期出现约 1.017 s 的记录间隔并以 `HOLD_CONTROL_STALL` 结束。前台页面在示教交接或暂时缺少 ROS 状态时继续维持短期页面许可。浏览器和后端分别终止正在按住的输入，恢复时仍须新按压。按住移动的控制周期改由单调时钟判断并在超限时同时记录 ROS 时钟周期，用于区分实际回调延迟与时钟跳变。

正式 overlay 构建通过，85 项网页/API 检查及 10 项隔离 ROS 回归通过，包括模拟暂停管理器之后停稳、保持松绳减力方向以及重新按压。按用户确认重启正式 ROS 与 8081，检查了松带、静止与踏板释放，启动后连续 10 次回读在线且就绪。日志为 `ros_hold_resume_20261201_103427.log`、`web_hold_resume_20261201_103427.log`，位于 `~/.local/state/fr5-traction/logs/`。本轮重启验证期间未执行真机位移。

## 空搜输入清理、实时页面控制和速度设置（2026-12-01）

控制管理器在按住移动完成时报告完成计数。网页后台看到完成后撤销之前的按压，迟到的续约只结束同一按压。前台许可通过同一 WebSocket 进行，使用服务器自己的单调时钟和状态回执，避免对每帧状态再发 HTTP 请求。新增加减力共用速度设置，默认 50 mm/s，范围 1–50 mm/s。锁向后有效，保存值应用到双向位移，搜索参数独立。

正式 overlay 构建通过。94 项网页/API 检查和 11 项隔离 ROS 回归通过，覆盖空搜后新按压、正反向 17.5 mm/s 和运动中拒绝修改。独立 Uvicorn 回环连续 25 次收发通过，并验证第二页面无法抢占和关闭连接撤销许可。排查时 8081 未收到机械臂实时反馈，踏板未枚举。测试未连接真机运动。

按现场确认重启正式 ROS 和 8081 后，驱动恢复实时反馈，校准完成，状态为 READY，读回加减力默认速度 50 mm/s。现场 CM6K 在 Windows 仍为 Shared，经 USB/IP 重新接入当前 WSL，8081 确认踏板上线，两键均已释放。正式日志为 `ros_hold_settings_20261201_143800.log` 和 `web_hold_settings_20261201_143800.log`，位于 `~/.local/state/fr5-traction/logs/`。未执行真机位移。

## 命令通道超时与重复停止重试（2026-12-01）

会话 `session_1796107290412` 已锁向后以 `HOLD_FEEDBACK_LOST` 结束。现场驱动先尝试两次 ServoMoveEnd、StopMotion 和下使能，排队的管理器停机又执行同样的请求，管理器等满 10 秒进入 `CARTESIAN_STOP_RESPONSE_TIMEOUT`。新增驱动停止失败标记，后到的普通停机请求直接回报失败，显式恢复仍需重新得到原伺服会话关闭的确认。ServoCart 传输异常记录命令、端口和等待时长，停止请求走新命令连接。未改变停止保护和人工恢复要求。97 项假控制柜检查通过。本次未重启或恢复真机，控制柜命令通道连续不回包的物理原因未获确认。

## 松绳位姿采集工具（2026-12-01）

独立采集页在 8083 使用现场驱动已有 ROS 订阅。现场检查收到连续位姿、力和静止反馈，正式采集文件由操作者首次点击时生成。隔离 ROS 域通过实际 HTTP 验证了拖拽和移动状态拒收、两个静止位姿追加保存、同步测力及 JSON 下载。工具没有发布运动指令、调用校准或重启正式服务。控制柜输出与工作站去基线数据可记录，传感器硬件原始数据未提供。

## 首批松绳姿态补偿部署（2026-12-01）

读取 `fr5_slack_wrench_150250_439882.json` 的 45 个位姿、4347 帧。用每个姿态的三轴中位数拟合固定偏置和旋转向量，以角度 0.10 rad、位置 0.18 m 为高斯残差权重尺度。留一位姿每次重拟合趋势和残差，力向量误差中位数 0.18 N、RMS 0.28 N、95 分位 0.48 N、最大 1.09 N。提取模型保存于 `ros2_overlay/src/fr_traction/config/fr5_slack_pose_compensation.json`，带采样文件 SHA-256。

正式 overlay 编译通过。94 项网页/API、97 项假控制柜和 12 项隔离 ROS 检查通过，包含带载启动保留受力、覆盖外拒绝开始搜索及搜索中离开覆盖时停止。经现场确认重启 ROS 和 8081；同一静止松绳位姿接口读数从 9.63 N 变为连续 8 帧 0.20–0.32 N，机械臂和踏板就绪。未进行真机带载或移动验证。正式日志位于 `~/.local/state/fr5-traction/logs/`，名称为 `ros_pose_compensation_20261201_152024.log` 和 `web_pose_compensation_20261201_152024.log`。

## Windows 与 WSL 时钟偏差引起的网页按压拒绝（2026-12-01）

网页日志出现加减力 HTTP 409。排查时 Windows 时钟比 WSL 慢约 1.4–1.7 秒，超过旧 HTTP 开始和续按的 300 ms 有效期。新版网页用 WebSocket 实时状态编号校验开始和续按，服务器以编号发出时的单调时间计算原有 300 ms 期限，连接撤销时清理编号。96 项检查通过。独立 HTTP 与 WebSocket 实测注入 1.5 秒时差，开始和六次续按均成功，松开立即清除模拟输入。现场确认后只重启 8081，ROS 继续运行，机械臂、踏板和姿态补偿就绪。日志为 `~/.local/state/fr5-traction/logs/web_server_time_20261201_152720.log`。本次未执行真机位移。

## 按住移动连续性修复（2026-12-01）

实体踏板的网页连接监测与鼠标前台权限分开。驱动从实时反馈线程报告运动反馈是否就绪。网页和开始指令共用反馈新鲜度判定。正常停止交接期间最多等待下一次实体踏板按压 350 ms，仍踩住且设备就绪时才接管。正式启动使用同机单调时钟核验按住移动意图，并记录松踏、连接失效和输入冲突等各自的停止原因。

正式 overlay 构建通过。100 项网页/API、98 项假 SDK 和 15 项隔离 ROS 检查通过。经现场确认重启正式 ROS 和 8081。8081 返回机械臂与踏板在线、姿态补偿可用、反馈健康、状态为 READY。已确认新版网页脚本与 ROS 按住意图话题生效，驱动和管理器均已订阅。日志为 `ros_hold_continuity_20261201_154117.log` 和 `web_hold_continuity_20261201_154117.log`，位于 `~/.local/state/fr5-traction/logs/`。本轮现场验证限于静止和实时通信。

## 命令连接、手动交接和补偿覆盖显示（2026-12-01）

独立驱动日志中，ROS 时间 1796112395 的故障先出现 ServoCart 的 20003 命令超时，随后 ServoMoveEnd、StopMotion 和下使能全部超时，导致停止未确认。现场另观察到空闲 20003 socket 处于 CLOSE-WAIT，20004 仍持续接收。新增发送前清退半关闭连接和故障后条件式手动交接。持续无回包的控制柜内部或网络起因仍待实际复现，日志新增请求阶段与同期反馈。

附件 `session_1796118933036` 仅用于排查补偿显示。该次按压正常松开，驱动确认切回手动。重启前实读当前静止位姿的最近采样归一化距离为 1.235，超出 1.0 覆盖阈值。页面把补偿不可用与牵引带物理状态分开显示。

101 项网页/API、106 项假 SDK 和 12 项隔离 ROS 检查通过。经现场确认重启 ROS 与 8081，连续回读 8 次确认控制柜手动、机械臂及踏板在线和反馈健康。当前位姿仍在补偿覆盖外，重启后没有锁定方向，找方向入口保持保护。未执行真机运动或注入真机故障。正式日志为 `ros_manual_handoff_20261201_180856.log` 和 `web_manual_handoff_20261201_180856.log`。

## 覆盖外允许起步（2026-12-01）

补偿样本距离不再禁止按住移动。覆盖外按模型估算力值，搜索遇到 3 N 暂停确认，覆盖外锁向验证阈值为 4.5 N。隔离 ROS 覆盖了启动时保留受力、覆盖外启动搜索、跨覆盖边界、稳定受力锁向和临界估值保持静止。101 项网页/API 和 13 项隔离 ROS 检查通过。

经现场确认重启 ROS，网页继续使用 8081，并提供新版脚本。连续 8 次确认原先被阻止的静止位姿仍在采样范围外，但加力入口已经就绪，机械臂处于手动模式、踏板在线。未执行真机运动。正式日志为 `ros_pose_estimate_20261201_181846.log`。

## 可配置的松绳与锁向阈值（2026-12-01）

按住移动正式默认值为 5 N 松绳、8 N 锁向，采样范围内外统一，网页参数可成组保存。网页/API 102 项、假 SDK 106 项、隔离 ROS 13 项通过。新回归验证 6 N 搜索、8 N 确认锁向、4.9 N 松绳重搜、保留减力方向以及禁止运动中或逆序设置。

经现场确认重启 ROS 和 8081。连续 8 帧确认两个阈值实际生效、补偿力约 1.10 N 判为松绳、机械臂手动且踏板在线，工作站等待牵引。未发送真机运动指令。日志为 `ros_hold_thresholds_20261201_183706.log` 和 `web_hold_thresholds_20261201_183706.log`。

## 实体拖拽后双踏板沿新方向（2026-12-01）

现场日志记录了实体拖拽退出后下一次加力仍进入 PRETENSION。原控制器在退出后的初次静止判定窗口未获得合格受力时会结束确认，随后才张紧时不会主动复查。现在停稳后持续确认，直到从超过松绳阈值的稳定张力取得新方向，或操作者在松绳时开始搜索。两踏板共用新方向，记录实际确认受力和向量。8 N 仍用于主动搜索。

15 项隔离 ROS 联调通过，包含停稳后由 4 N 增至 6 N、覆盖外、左脚或右脚先踩和后续反向沿同一新轴。经现场确认重启 ROS，连续 8 次静止回读确认 READY、手动模式和踏板在线。未执行真机位移。日志为 `ros_teach_relock_20261201_184742.log`。

## 实体拖拽后首次按压锁定最新方向（2026-12-02）

上一版在取得第一段稳定反馈时就锁定方向。如果停稳后、踩踏前张力方向再次变化，首次运动仍用先前方向。现改为在等待按压期间刷新稳定方向，首次有效加力或减力时锁定。驱动对伺服状态直接过渡到手动示教的歧义帧查询实际示教状态，确认后上报拖拽。

正式 overlay 构建通过。18 项隔离 ROS 检查通过，覆盖拖拽后张力方向从 +Y 变为 +Z、左右脚分别先踩、锁向后另一脚沿同轴反向运动。109 项假 SDK 检查和 84 项网页及 API 检查通过，另有 22 项网页及 API 检查按原有条件跳过。真机运动待一体机现场复核。

## FR5 反馈重连与停止归档（2026-12-02）

以会话 `session_1796190314977` 为例修复 20004 接收退出后无法恢复、拆包/粘包解码与停止确认前归档的问题。隔离构建通过。113 项驱动检查通过，含本机回环 TCP 的 EOF、重复帧、重连和 20003 建连阶段注入故障。22 项隔离 ROS 检查通过，覆盖松踏停止确认成功、被拒绝和超时的归档与锁定。运行中的真机栈未重启，实机报文和现场链路仍待复核。此次未确认 20003 初始失效的设备或网络根因。

## 启动后可直接减力（2026-12-02）

隔离构建通过。启动就绪且还没有牵引方向时，减力按钮和右踏可以沿按下时的工具 Z+ 移动。隔离回归检查旋转后的工具 Z+、松手后的零速及后续工具 Z− 加力搜索。离线预览验证了启动减力和松开停止。110 项网页及 API 检查通过。未启动或重启真机。

## 20003 建连超时后的自动恢复（2026-12-02）

会话 `session_1796193344363` 的驱动日志确认 `ServoCart` 在发送前的 TCP 建连阶段超时，停止指令同样暂时无法建连。约 54 秒后驱动已确认结束伺服并切回手动，旧软件仍停在故障。隔离构建、122 项驱动检查和 24 项隔离 ROS 检查通过，涵盖停止失败后再次确认、控制柜保护和持续按压的阻断，以及没有确认恢复事件时保留故障。恢复成功后保留校准，下一次运动需要新的按压。真机自动恢复尚未验收。

## 实时力显示（2026-12-02）

107 项网页及 API 检查通过，覆盖待机和运动的实时读数、100 N 以上显示、反馈缺失时断线和 60 秒滑动窗口。Windows Edge 用注入反馈验证 1366×768 和 400×780 两种尺寸的布局及曲线绘制。8081 已提供新版静态页面。设备状态只读核对为按住移动，仍报告旧目标力上限字段 100 N。此次没有执行机械臂运动或检查控制柜内部阈值。

恢复分段进度条并移除大号力值和曲线旁的文字标题后，108 项网页及 API 检查通过。测试覆盖四段边界、段内插值、150 N 满格及断流清空。Windows Edge 注入反馈验证桌面和窄屏在 65 N 时半格、180 N 时满格，大号力值仍为 180.0 N。
