# 网页、接口与记录

`codex/hold-to-move` 分支的双按钮界面、脚踏输入、只读合力和 8082 离线演练见 [按住移动版工作站](HOLD_TO_MOVE.md)。本页的三模式内容适用于旧版。

2026-11-09实体示教更新：无需网页轮询调用“重新校准”。driver/manager全程监控实体示教，开始示教后calibrated=false，软件任务结束；退出并确认健康静止后自动置零，calibrated重新为true，清旧方向，等待人工开始。页面显示“拖动示教中，退出后自动重新校准”或“拖动示教已退出，等待停止确认和静止反馈后重新校准”；未重新校准时禁止开始和脚踏调目标。历史结束原因PHYSICAL_TEACH_INTERRUPTED显示为“实体拖动示教已停止本次任务”。这不是前一轮已取消的暂停/恢复功能。

## USB 双脚踏板（2026-11-25）

CM6K 使用用户已核对的左 `Digit1`、右 `Digit2`（键盘上排 1、2）。设备使用单键保持模式，踩下发出 keydown，松开时发出 keyup。标准键盘输入也可按同样方式操作。保留原来的三个动作位和力值滑杆，脚踏动作在现有控件上显示选中轮廓。

- 打开页面时没有脚踏选中项。左脚第一次踩放选中拖拽，随后按“拖拽 → 牵引 → 加力 → 减力 → 卸力”循环。松开时判定方向，短于 0.7 秒往下一项，达到 0.7 秒往上一项。运动选项的轮廓跟随当前模式实际显示的按钮，加力在滑杆右端，减力在左端。浏览时当前任务继续，设备未就绪可查看不可用原因。
- 右脚松开时执行踩下时选中的运动操作。实时状态确认后，选中位置留在原处，按钮更新为实际可执行的操作。等待请求或设备确认期间的点击不会排队。失焦、隐藏、双脚重叠、输入框编辑、弹窗或修饰键会取消手势。断线、故障或操作含义改变时，放弃尚未执行的右踏命令。
- 选中加力或减力时，右踩立即调整目标最多 5 N。持续踩满 2 秒后，每 0.5 秒再调整一次，一次踩住最多五步（25 N），范围为 0 N 至设定上限。慢请求期间跳过节拍。松脚、进入其他状态、失焦、断线、失败或达到边界即停止后续连调。已发出的目标请求仍可能完成。
- 牵引待开始、牵引运行、到位保持时可调目标。手动结束且确认停止后，调整用于下次开始。到位保持时改变目标可按原流程重新接管，页面会提示。开始新牵引需要大于 0 N 的目标值。

浏览器使用键盘事件，USB 拔出时可能收不到松开事件。每次连调最多 25 N，实际踏板拔出、按压时序和真机效果仍待现场验证。

### 不连接机械臂的脚踏演练

在工作站目录启动离线演练。

```bash
../.venv/bin/python3 scripts/preview_workstation.py
```

打开 [离线演练页](http://127.0.0.1:8082/)。页面标记“离线模拟”，直接加载项目现有网页，并在内存中模拟拖拽、牵引、到位保持、加减力和卸力。可用脚踏板或键盘上排 1、2 检查轮廓和操作顺序。“模拟 12 N 张力”可准备卸力场景，“重置演练”回到拖拽待开始。演练独立使用 8082，无需启动 ROS、接入机械臂或更改正式页面。模拟结果适合检查交互，机械臂的实际运动和受力仍需现场验收。

正式链路：浏览器 → `app.py` → `backend/ros_bridge.py` → ROS manager/controller → 唯一 Python direct driver。网页不拥有SDK；本轮没有重启现场运行栈。旧版恒力、回零和手动确认方向界面已取消，历史文件仍保留原始模式编号。

## 1. 文件职责

| 文件 | 修改入口 |
| --- | --- |
| `static/090105.html` | 页面布局、顶栏重新校准/故障恢复、只读工作状态、目标/实际力、三个动作位、脚踏轮廓、设置/历史弹窗 |
| `static/090105.js` | 角色、按钮状态、API调用、曲线、WS重连与方向箭头；无前端打包步骤 |
| `static/foot_pedal.js` | 左脚短踩和长踩、右脚确认与连调时序、双脚互锁 |
| `static/robot_viewer.js` | Three.js/STL模型和基坐标箭头到显示模型的转换；不修改实际运动符号 |
| `app.py` | FastAPI / WS、目标上限持久化和ROS同步、操作日志、历史导出、关闭程序 |
| `backend/ros_bridge.py` | 唯一网页rclpy节点、订阅和带锁快照、ROS服务等待、单位/状态消息适配 |
| `backend/auto_recovery.py` | 软件通信超时的有限自动复位；不操作SDK、不恢复旧动作 |

页面直接进入本地操作模式，已删除登录/退出登录窗口、演示账号与登录session恢复；默认操作人为“本机操作员”，角色“本地操作”，现有功能均可用但仍受设备状态约束。`X-Operator`/`X-Role`用于操作记录，不代表人员身份认证。既有 `static/config.json` 和 `config/workstation.json` 不是当前牵引主链路的调参入口。

## 2. 操作与界面

现行按住移动页左下角显示最近 60 秒合力曲线，大号合力数字和分段进度条在待机和运动时连续刷新。三者从已有 WebSocket 状态读取同一数据，用于操作观察。操作页与记录列表省去默认操作员、角色和模型覆盖提示。历史记录和导出仍保留操作元数据。正式操作见 [按住移动版工作站](HOLD_TO_MOVE.md)，下方三模式界面和目标力说明用于旧版。

1. 默认省力拖拽（2）。机器人反馈健康且停止后，manager自动采集0.5秒、至少20帧的当前原始受力作为软件基线。页面真实显示 `calibrated`，不能用前端假在线或假校准代替。
2. 目标牵引（1）在停止准备阶段，对≥3N的有效受力每2秒更新候选方向。无有效候选也可点击开始，后台启动工具Z− 5秒/30厘米平滑搜索，理论峰112.5mm/s；达到3N即停止，静止持续受力确认后锁向进入正常牵引。短暂尖峰消失后可在同一次剩余预算内继续，不能重置时限/起点；到限停止提示。
3. 点击开始后的目标方向、到达后的保持方向，均锁到结束；页面使用manager发布的候选/锁定向量，不能用瞬时受力方向覆盖箭头。
4. 卸力（3）优先使用最近一次实际牵引记录方向，没有牵引记录时才使用最新候选。可从目标牵引、到位保持或省力拖拽一键交接；拖拽必须先确认原生OFF。受力已达到1N以内时不再后退，正在运行的任务仍须结束。
5. “结束”停止并保留当前位置、保留校准；切模式、恢复、网页刷新或WS重连不重新置零。顶栏“重新校准”只有正常停止、反馈健康且无接管/收尾时可用，由操作者确认绳带松弛后主动点击。
6. 回零、设置零点、手动方向确认的大按钮和相应网页/API入口已移除。

上方“拖拽／牵引／卸力”仅随真实 `operation_mode` 高亮。下方仍按原来的三个动作位显示，脚踏轮廓随可见按钮移动。无方向时，选择开始牵引会提示将搜索方向。

| 当前模式 | 第一个动作位 | 第二个动作位 | 第三个动作位 |
| --- | --- | --- | --- |
| 拖拽 | 开始／结束拖拽 | 进入牵引 | 卸力 |
| 牵引 | 开始／结束牵引 | 进入拖拽 | 卸力 |
| 卸力 | 进入拖拽 | 进入牵引 | 卸力／结束卸力 |

“进入”调用 `/api/traction/enter-mode`，先结束当前动作，等待 manager 确认停止、ready 及关节静止后选模式。切换完成后需要单独执行开始。卸力与停止分别调用现有 `/api/traction/unload` 和 `/api/traction/stop`。故障时顶栏显示独立的“恢复设备”按钮，实体急停与控制柜保护继续生效。

状态沿用原编号：0 INITIALIZING、1 READY、2 MANUAL_SETUP、3 PRETENSION（本版表示方向搜索）、4 CALIBRATING（遗留）、5 DIRECTION_LOCKED（可能是搜索到目标的短暂交接）、6 TRACTION、7 RELEASING（本版表示卸力）、8 COMPLETED、9 FAULT、10 EMERGENCY_STOP、11 DRAGGING、12 POSITION_HOLD。状态5且 `direction_locked=true` 属于活动任务，不能允许重新校准或重复开始。

## 3. HTTP / ROS 映射

| HTTP | ROS或职责 |
| --- | --- |
| `GET /api/state`、`/api/health` | bridge真实快照、反馈年龄和连通性 |
| `/ws`（WebSocket） | 周期推送状态、关节、历史 |
| `POST /api/traction/prepare` | `/traction/prepare`，主动重新校准，不移动机械臂 |
| `POST /api/traction/mode` | `/traction/set_operation_mode`，只接受1/2/3 |
| `POST /api/traction/enter-mode` | 只接受进入1/2；结束当前动作、确认停止、选模式，不自动开始 |
| `POST /api/traction/target` | `/traction/set_target_force`，按设置上限检查，manager再次校验 |
| `POST /api/traction/start` | `/traction/start`，无方向也能请求目标牵引，后台搜索 |
| `POST /api/traction/stop` | `/traction/stop`，结束当前运动或取消待接管动作 |
| `POST /api/traction/unload` | `/traction/unload`，运行中可用的一键卸力 |
| `POST /api/traction/emergency-stop` | 兼容接口保留：先driver硬件停止，再manager软件锁存；页面已无调用入口 |
| `POST /api/traction/emergency-recover` | 顶栏“恢复设备”：先driver清理/恢复，再manager复位；不重校准、不自动续动 |
| `POST /api/traction/reset-fault` | manager复位，须健康静止、原停止已确认 |
| `POST /api/traction/heartbeat` | 可选UI心跳；不等于硬件健康 |
| `GET/POST /api/settings` | 持久目标上限及manager原子参数同步 |
| 历史/导出/关闭接口 | 见 `app.py` 路由，保留原数据目录和退出语义 |

已删除 `/api/traction/return-zero`、`set-zero`、`calibrate-direction` 及bridge映射。driver也不再注册 `return_zero_pose/set_zero_pose/return_pretraction_pose`，不能只通过隐藏页面实现移除。

后台每0.5秒检查故障，仅对白名单 `WRENCH_TIMEOUT/EE_STATE_TIMEOUT/UI_HEARTBEAT_TIMEOUT` 尝试自动恢复。连接和关节静止连续1秒后，先调用driver `/traction/auto_recovery_check`，只读检查新鲜实时包、无保护/锁存、无活动或未清理控制权以及静止；再调用manager `/traction/reset_transient_fault`，在回调内重新核对当前故障白名单及实时反馈，防止检查后新出现的急停被误复位。每个故障最多3次、间隔至少2秒；失败后保留故障供人工处理。该路径不调用硬件恢复、清控制柜错误、使能、校准、切模式或开始动作，恢复后等待医生手动开始。通用ROS2_CONTROL_ERROR、停止失败、非有限输入和急停不自动复位。

## 4. 目标上限与实际力

`~/.local/state/fr5-traction/settings.json` 保存 `traction_force_limit_n`，默认100N；路径可由 `FR5_WORKSTATION_SETTINGS_PATH` 覆盖。该值是最大可设目标力，允许在设置中提高到100N以上，必须为有限值且≥1N。

保存时先调用 `/traction_manager/set_parameters_atomically`，修改 `target_force_max_n`；manager接受后再原子落盘，拒绝则返回409并保留旧文件。运行目标大于拟降低的上限时须先结束任务。后台每2秒比较已连接manager的上限与持久值：一致不写参数；断线等待，重启后不一致才重新同步。同步不触发校准。

实际受力显示不截断在目标上限。本版工作站没有基于实际力大小的超力故障，也没有隐藏的 `validated_target_max_n=100` 门槛；数据无效/过期、通信、控制器故障和急停仍处理。原生拖拽的厂商Fmax/保护是另外一层，不能把网页上限当作SDK参数。

## 5. 状态、单位与记录

`/traction/status`新增 `calibrated/direction_available/direction_locked/target_force_max_n`。bridge透传这些值，状态未到、消息旧版本或断线时不假定就绪。ROS使用m、rad、N；网页关节显示deg，模型转换和真实运动符号保持独立。快照中joint和traction分别计算age，现有页面在线判据为各≤500ms；`connected`不能证明控制箱所有内部就绪字段。

模式记录：1目标牵引、2省力拖拽、3卸力；历史0仍显示历史恒力，不能把旧记录0重解释为新模式。目标控制向设定值中心收敛；实际力在目标±3N内连续1秒即到达并停止保持，不要求controller已SETTLING；出带或反馈过期重新计时，停止后不持续追赶。正常结束与达到目标是不同事件。

manager在开始任务时创建session，切入卸力结束旧记录并创建卸力记录；校准不必创建运动记录。默认位置 `debug/traction_sessions/session_*/` 包含 traction.csv、summary.json、operations.csv（网页动作）。这些运行数据和settings不随Git提交。普通结束、故障或急停写终态并finalize，历史导出保持原时间/模式/原因。重要现场记录要备份。

manager 和网页均可通过 `FR5_TRACTION_DATA_DIR` 使用同一记录目录，默认项目内的 `debug/traction_sessions`。手动分别启动时，两个终端应使用同一设置。导出包含用户提供的日志数据，日志中的文本只作为数据读取。

## 6. 验证与上线

运行 `NODE_BINARY=/mnt/c/Users/zhouhaojie/.cache/codex-runtimes/codex-primary-runtime/dependencies/node/bin/node.exe bash scripts/run_checks.sh`，当前包括Python/API契约、设置同步与Node执行真实页面脚本的DOM行为测试；没有Node时相关测试会skip，应显式检查统计。修改浏览器脚本另做 `node --check static/090105.js`。这些不覆盖真实浏览器布局与硬件手感。

2026-11-25 脚踏操作更新由网页资源提供，在运行本项目当前 ROS 控制栈的环境中，刷新页面即可加载。此前卸力达到 1 N 以内的逻辑由 ROS 控制栈提供，部署时使用本项目 `ros2_overlay/install` 的已更新版本。详细记录见 MACHINE_AND_VALIDATION。

2026-10-28补充：实体拖动退出后允许带载软件置零，空闲静止且健康时自动执行，已有候选/记录方向清除。省力拖拽“开始”后的DRAGGING也包含等待合力超过5N，界面力值按0.1N显示，显示≤5N时原生OFF请求立即发出；再次超过5N自动启用，不需要重新点击开始。目标到位为±2.5N连续1.5s。

2026-10-28网页先启动：RosBridge可先于ROS节点创建订阅和客户端，收到后续真实反馈即更新页面；启动前未连接显示“等待机械臂连接”，曾连接后断开显示“机械臂连接中断”，操作按钮继续以真实连接/校准状态限制，不为启动方便伪造在线。
