const sessionUser = { name: '本机操作员', role: '本地操作' };
const MODE_LABELS = { 0: '恒力牵引（历史）', 1: '牵引', 2: '拖拽', 3: '卸力' };
const FEEDBACK_MAX_AGE_MS = 350;
const INPUT_LEASE_MS = 300;
const PRESENCE_REFRESH_MS = 100;
const INPUT_REQUEST_TIMEOUT_MS = 180;
const FORCE_CHART_WINDOW_MS = 60_000;
const HOLD_BUTTONS = { increaseBtn: 1, decreaseBtn: -1 };
let pageId;
let nextPress = 0;
let presenceSequence = 0;
let presenceVisible = false;
let presenceUntil = 0;
let presencePending = null;
let presenceSentAt = -Infinity;
let streamControl = null;
let streamEpoch = 1;
let echoedChallenge = 0;
let pageInterrupted = false;
let simulation = false;
let universalDigits = false;
let lastStateAt = 0;
let dataOnline = false;
let robotWasConnected = false;
let holdEnabled = false;
let calibrated = false;
let controllerReady = false;
let inputFeedbackHealthy = true;
let reverseAvailable = false;
const forceSamples = [];
let forceGap = true;
let tractionState = 0;
let holdDirection = 0;
let stateMessage = '';
let currentWorkStatus = '等待机械臂连接';
let recoveryPending = false;
let calibrationPending = false;
let records = [];
let historyPending = false;
let stateSocket = null;
let reconnectHandle = null;

const REASON_LABELS = {
  WRENCH_TIMEOUT: '力数据超时',
  EE_STATE_TIMEOUT: '位置数据超时',
  ROS2_CONTROL_ERROR: '运动控制异常',
  CARTESIAN_STOP_FAILED: '伺服停止未确认，请检查控制器后恢复',
  CARTESIAN_STOP_RESPONSE_TIMEOUT: '伺服停止尚未确认，请检查设备后恢复',
  CALIBRATION_TOO_FEW_SAMPLES: '方向数据不足',
  LATERAL_FORCE_LIMIT: '横向力过大',
  LATERAL_FORCE: '横向力过大',
  UI_HEARTBEAT_TIMEOUT: '页面连接中断',
  NORMAL_RELEASE_COMPLETED: '已正常结束',
  CONSTANT_FORCE_STOPPED: '恒力牵引已结束',
  DRAG_COMPLETED: '拖拽已完成',
  POSITION_TRACTION_COMPLETED: '目标牵引已完成',
  POSITION_TRACTION_STOPPED: '目标牵引已结束',
  UNLOAD_COMPLETED: '卸力完成',
  UNLOAD_BELOW_5N: '卸力完成',
  UNLOAD_AT_OR_BELOW_1N: '卸力完成',
  UNLOAD_TIMEOUT: '卸力超时已停止',
  TARGET_TRACTION_STOPPED: '目标牵引已结束',
  PHYSICAL_TEACH_INTERRUPTED: '实体拖动示教已停止本次任务',
  SWITCHED_TO_UNLOADING: '已切换卸力',
  DIRECTION_SEARCH_NO_FORCE: '未找到牵引方向。请松开，调整绳带后重新按住加力',
  DIRECTION_SEARCH_CONTACT_UNSTABLE: '搜索受力未保持稳定，已停止；请张紧绳带后重新开始',
  DIRECTION_SEARCH_FORCE_ESTIMATE_UNCERTAIN: '未能确认牵引方向，请调整绳带后重试',
  DIRECTION_SEARCH_CANCELLED: '已取消方向获取',
  DIRECTION_SEARCH_FEEDBACK_INTERRUPTED: '方向获取因反馈中断而停止',
  HOLD_JOINT_LIMIT: '已到关节提前限位',
  HOLD_RELEASED: '已松开停止',
  HOLD_RECORD_UNAVAILABLE: '无法保存牵引记录，请检查存储后重试',
  HOLD_LIMITS_UNAVAILABLE: '位移检查未通过，已停止。请松开后重试',
  HOLD_FEEDBACK_LOST: '运动反馈中断，已停止。请松开后重试',
  HOLD_INTENT_LOST: '按住信号中断，已停止。请松开后重试',
  HOLD_CONTROL_STALL: '运动指令更新中断，已停止。请松开后重试',
  HOLD_INPUT_TIMEOUT: '网页按住信号超时，已停止',
  HOLD_PAGE_LINK_LOST: '操作页面连接中断，已停止',
  HOLD_PEDAL_INTERRUPTED: '踏板输入中断，已停止',
  HOLD_PEDAL_DISCONNECTED: '踏板连接中断，已停止',
  HOLD_INPUT_CONFLICT: '检测到两个冲突的操作输入，已停止',
  HOLD_POSE_COMPENSATION_UNSUPPORTED: '当前无法确认牵引方向，请调整绳带后重试',
  UNLOAD_STOPPED: '卸力已结束',
  DIRECTION_SEARCH_EXHAUSTED: '未检测到有效受力，请调整绳带后重试'
};

const $ = id => document.getElementById(id);
const toast = message => {
  $('toast').textContent = message;
  $('toast').classList.add('show');
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => $('toast').classList.remove('show'), 2200);
};
const formatTime = date => new Intl.DateTimeFormat('zh-CN', {
  year: 'numeric', month: '2-digit', day: '2-digit',
  hour: '2-digit', minute: '2-digit', second: '2-digit', hour12: false
}).format(date).replaceAll('/', '-');

function simpleReason(value) {
  if (!value) return '';
  const text = String(value);
  return REASON_LABELS[text] || (/[一-鿿]/.test(text) ? text : '操作失败');
}


function simpleErrorMessage(error) {
  const text = String(error?.message || '').replace(/^POWER_NOT_SAFE: */, '');
  return /[一-鿿]/.test(text) ? text : '操作失败，请检查设备';
}

function recoveryErrorMessage(error) {
  const text = String(error?.message || '');
  if (/牵引服务超时|timeout/i.test(text)) return '恢复设备等待超时，请检查连接后重试';
  if (/emergency stop input/i.test(text)) return '请先释放实体急停，再点击恢复设备';
  if (/Cartesian servo session|ServoMoveEnd/i.test(text)) return '机械臂运动状态尚未清理，请检查设备';
  if (/force sensor/i.test(text)) return '力传感器未恢复，请检查设备';
  if (/did not enter manual|Mode\(1\)/i.test(text)) return '机械臂未切换到手动模式，请检查示教器';
  if (/robot enable|manual mode could not be enabled/i.test(text)) return '机械臂未成功上使能，请检查设备';
  return /[一-鿿]/.test(text) ? text : '恢复设备失败，请检查设备状态';
}

async function postJson(path, body = {}, { keepalive = false, controller, timeoutMs = 0 } = {}) {
  const headers = { 'Content-Type': 'application/json' };
  if (sessionUser) {
    headers['X-Operator'] = encodeURIComponent(sessionUser.name);
    headers['X-Role'] = encodeURIComponent(sessionUser.role);
  }
  headers['X-Operation-Detail'] = encodeURIComponent(JSON.stringify(body));
  const request = controller || (timeoutMs ? new AbortController() : null);
  const timer = timeoutMs ? setTimeout(() => request.abort(), timeoutMs) : null;
  try {
    const response = await fetch(path, {
      method: 'POST', headers, keepalive, signal: request?.signal, body: JSON.stringify(body)
    });
    const data = await response.json();
    if (!response.ok) throw Object.assign(new Error(data.detail || '操作失败'), { status: response.status });
    return data;
  } finally {
    if (timer !== null) clearTimeout(timer);
  }
}

let shutdownPending = false;
async function shutdownProgram() {
  if (shutdownPending) return;
  shutdownPending = true;
  const confirmButton = $('confirmShutdownBtn');
  confirmButton.disabled = true;
  $('cancelShutdownBtn').disabled = true;
  confirmButton.textContent = '正在关闭…';
  $('shutdownPrompt').textContent = '正在停止牵引并确认下使能，请保持绳带无载。不需要再次点击。';
  try {
    const result = await postJson('/api/system/shutdown', {load_removed: true});
    $('shutdownPrompt').textContent = result.message || '已确认下使能，正在关闭程序。';
  } catch (error) {
    shutdownPending = false;
    confirmButton.disabled = false;
    $('cancelShutdownBtn').disabled = false;
    confirmButton.textContent = '确认关闭';
    $('shutdownModal').classList.add('hidden');
    toast(simpleErrorMessage(error));
  }
}

async function recoverDevice() {
  if (recoveryPending || !dataOnline || ![9, 10].includes(tractionState)) return;
  recoveryPending = true;
  stopLocalInput();
  applyPermissions();
  try {
    await postJson('/api/traction/emergency-recover');
    toast('设备已尝试恢复，请确认状态后手动开始');
  } catch (error) {
    toast(recoveryErrorMessage(error));
  } finally {
    recoveryPending = false;
    applyPermissions();
  }
}

function renderRecords() {
  const keyword = $('recordSearch').value.trim().toLowerCase();
  const status = $('recordStatusFilter').value;
  const list = records.filter(record =>
    record.id.toLowerCase().includes(keyword)
    && (!status || record.status === status)
  );
  $('recordsBody').innerHTML = list.length
    ? list.map(record => `<tr><td>${record.id}</td><td>${record.mode}</td><td>${record.start}</td><td>${record.end}</td><td>${record.average}</td><td>${record.maximum}</td><td>${record.status}</td><td>${record.reason}</td><td><button class="secondary-btn row-export-btn" data-export-session="${record.id}">导出日志</button></td></tr>`).join('')
    : '<tr><td colspan="9" class="empty">暂无符合条件的牵引记录</td></tr>';
}

function builtinTimeText(value) {
  if (!value || !Number.isFinite(Number(value.sec))) return '--';
  return formatTime(new Date((Number(value.sec) * 1000) + Number(value.nanosec || 0) / 1e6));
}

async function refreshHistory() {
  if (historyPending) return;
  historyPending = true;
  try {
    const response = await fetch('/api/traction/history', { cache: 'no-store' });
    if (!response.ok) return;
    const history = await response.json();
    records = (history.summaries || [])
      .filter(summary => summary.stop_reason !== 'PREPARE_RESTARTED_AFTER_BASELINE_RESET')
      .map(summary => ({
        id: summary.session_id || '--',
        mode: MODE_LABELS[Number(summary.operation_mode ?? 0)] || '未知模式',
        start: builtinTimeText(summary.start_time),
        end: builtinTimeText(summary.end_time),
        average: Number(summary.average_force_n || 0).toFixed(1),
        maximum: Number(summary.max_force_n || 0).toFixed(1),
        status: Number(summary.final_state) === 8 ? '已完成' : '异常终止',
        reason: simpleReason(summary.stop_reason) || '--'
      }));
    renderRecords();
  } catch (_) {
    // The page remains usable; the next poll retries without fabricating data.
  } finally {
    historyPending = false;
  }
}

function exportRecords() {
  if (!records.length) return toast('暂无牵引记录');
  const link = document.createElement('a');
  link.href = '/api/traction/export/latest';
  link.download = `牵引记录_${new Date().toISOString().slice(0, 10)}.csv`;
  link.click();
}

function exportSession(sessionId) {
  if (!sessionId || !sessionId.startsWith('session_')) return toast('记录编号无效');
  const link = document.createElement('a');
  link.href = `/api/traction/export/session/${encodeURIComponent(sessionId)}`;
  link.download = `${sessionId}_完整日志.zip`;
  link.click();
}

function foreground() {
  return !pageInterrupted && !document.hidden &&
    document.querySelectorAll('.modal-mask:not(.hidden)').length === 0;
}

function freshState() {
  return performance.now() - lastStateAt < FEEDBACK_MAX_AGE_MS;
}

function freshFeedback() {
  return dataOnline && freshState();
}

function isTeaching() {
  return tractionState === 11 || (!controllerReady && stateMessage.includes('示教'));
}

function canContinue() {
  return Boolean(pageId) && foreground() && freshFeedback() && inputFeedbackHealthy && holdEnabled && calibrated &&
    !recoveryPending && !calibrationPending && ![0, 4, 9, 10].includes(tractionState) && !isTeaching();
}

function canStart(direction) {
  return canContinue() && operationPageReady() &&
    controllerReady && holdDirection === 0 &&
    (direction > 0 || reverseAvailable);
}

function operationPageReady() {
  return simulation || (streamControl
    ? presenceVisible && streamControl.epoch === streamEpoch
    : performance.now() < presenceUntil);
}

function applyPermissions() {
  const held = inputHold.direction() || (freshFeedback() ? holdDirection : 0);
  const waitingForPage = !simulation && controllerReady && freshFeedback() &&
    holdEnabled && calibrated && held === 0 && ![0, 4, 9, 10].includes(tractionState);
  const pageBlock = waitingForPage ? (
    !foreground() ? '请返回工作站页面' :
      streamControl?.busy ? '另一个页面正在控制' :
        !operationPageReady() ? (streamControl ? '等待页面控制连接' : '正在确认操作页面') : ''
  ) : '';
  $('workStatus').textContent = pageBlock || currentWorkStatus;
  for (const [id, direction] of Object.entries(HOLD_BUTTONS)) {
    const button = $(id);
    button.setAttribute('aria-disabled', String(!canStart(direction)));
    button.setAttribute('aria-pressed', String(held === direction));
    button.classList.toggle('is-held', held === direction);
    button.title = direction < 0 && !reverseAvailable
      ? '还没有可用于减力的牵引方向' : '按住移动，松开停止';
  }
  const faulted = [9, 10].includes(tractionState);
  $('recoverBtn').classList.toggle('slot-hidden', !faulted);
  $('recoverBtn').disabled = !freshFeedback() || recoveryPending;
  $('prepareBtn').disabled = !freshFeedback() || !holdEnabled || !controllerReady ||
    faulted || held !== 0 || recoveryPending || calibrationPending;
}

async function sendPresence(visible) {
  if (streamControl) {
    if (!visible && presenceVisible) {
      streamEpoch++;
      if (stateSocket?.readyState === 1) {
        stateSocket.send(JSON.stringify({visible: false, epoch: streamEpoch}));
      }
    }
    const challenge = streamControl.challenge;
    presenceVisible = visible;
    if (challenge !== echoedChallenge && stateSocket?.readyState === 1) {
      stateSocket.send(JSON.stringify({
        visible: visible ? true : undefined, watch_pedal: true, epoch: streamEpoch, challenge,
        held: visible ? inputHold.renewal?.() : undefined
      }));
      echoedChallenge = challenge;
    }
    return;
  }
  if (simulation || !pageId || (visible && presencePending) || (!visible && !presenceVisible)) return;
  const startedAt = performance.now();
  if (visible && presenceVisible && startedAt - presenceSentAt < PRESENCE_REFRESH_MS) return;
  const sequence = ++presenceSequence;
  presenceVisible = visible;
  if (visible) presenceSentAt = startedAt;
  const controller = visible ? new AbortController() : null;
  if (!visible) {
    presenceUntil = 0;
    presencePending?.abort();
  }
  presencePending = controller;
  try {
    const response = await postJson('/api/traction/pedal-presence', {
      page_id: pageId, sequence, visible, sent_at_ms: Date.now()
    }, { keepalive: !visible, controller, timeoutMs: visible ? INPUT_REQUEST_TIMEOUT_MS : 0 });
    if (visible && sequence === presenceSequence && response.success) {
      presenceUntil = startedAt + INPUT_LEASE_MS;
    }
  } catch (_) {
    // The backend expires the presence signal independently if this request is lost.
  } finally {
    if (controller === presencePending) presencePending = null;
    applyPermissions();
  }
}

function updatePresence() {
  // Foreground presence and permission to move are independent. A live page
  // can keep its lease while the controller finishes a stop or physical teach.
  void sendPresence(foreground() && freshState() &&
    !recoveryPending && !calibrationPending &&
    (holdEnabled || presenceVisible) && ![9, 10].includes(tractionState));
}

const inputHold = createPressHold({
  canStart, canContinue,
  send: (action, direction, press_id) => postJson('/api/traction/hold', {
    action, direction, press_id, page_id: pageId, sent_at_ms: Date.now(),
    stream_challenge: streamControl?.challenge
  }, action === 'stop' ? { keepalive: true } : { timeoutMs: INPUT_REQUEST_TIMEOUT_MS }),
  makeId: () => pageId + ':' + (++nextPress),
  onChange: applyPermissions,
  onFailure: error => toast(simpleErrorMessage(error))
});

function stopLocalInput() {
  inputHold.reset();
  void sendPresence(false);
}

function renderConnection() {
  const offline = robotWasConnected ? '机械臂连接中断' : '等待机械臂连接';
  $('armStatus').textContent = dataOnline ? '通信正常' : offline;
  $('armStatus').classList.toggle('offline', !dataOnline);
  if (!dataOnline) {
    currentWorkStatus = offline;
    $('workStatus').classList.remove('running');
  }
}

function renderTension(sample, ropeSlack) {
  const hasForce = dataOnline && calibrated && Number.isFinite(sample) && sample >= 0;
  const tensionDetected = hasForce && (typeof ropeSlack === 'boolean' ? !ropeSlack : sample >= 1);
  const tensionState = $('tensionState');
  tensionState.textContent = !hasForce ? '—' : tensionDetected ? '张紧' : '松弛';
  tensionState.classList.toggle('tight', tensionDetected);
}

function drawForceChart(now = performance.now()) {
  const start = now - FORCE_CHART_WINDOW_MS;
  while (forceSamples.length && forceSamples[0].at < start) forceSamples.shift();

  const canvas = $('forceCanvas');
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return;
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  const ratio = window.devicePixelRatio || 1;
  const pixelWidth = Math.round(width * ratio);
  const pixelHeight = Math.round(height * ratio);
  if (canvas.width !== pixelWidth) canvas.width = pixelWidth;
  if (canvas.height !== pixelHeight) canvas.height = pixelHeight;
  ctx.setTransform(pixelWidth / width, 0, 0, pixelHeight / height, 0, 0);
  ctx.clearRect(0, 0, width, height);

  const peak = forceSamples.reduce((max, point) => Math.max(max, point.force), 4);
  const interval = peak / 4;
  const magnitude = 10 ** Math.floor(Math.log10(interval));
  const tick = [1, 2, 5, 10].find(step => step * magnitude >= interval) * magnitude;
  const top = 14;
  const bottom = height - 23;
  ctx.font = '12px "Microsoft YaHei", sans-serif';
  const topLabel = `${4 * tick} N`;
  const left = Math.max(29, Math.ceil(ctx.measureText(topLabel).width) + 10);
  const right = width - 13;
  const xAt = at => left + (at - start) / FORCE_CHART_WINDOW_MS * (right - left);
  const yAt = force => bottom - force / (4 * tick) * (bottom - top);

  ctx.strokeStyle = '#e2e8f0';
  ctx.fillStyle = '#52647d';
  ctx.lineWidth = 1;
  ctx.textBaseline = 'middle';
  ctx.textAlign = 'right';
  ctx.beginPath();
  for (let index = 0; index <= 4; index++) {
    const force = index * tick;
    const y = yAt(force);
    ctx.moveTo(left, y);
    ctx.lineTo(right, y);
    ctx.fillText(index === 4 ? topLabel : String(force), left - 6, y);
  }
  ctx.stroke();
  ctx.textAlign = 'left';
  ctx.fillText('−60 秒', left, bottom + 13);
  ctx.textAlign = 'center';
  ctx.fillText('−30 秒', (left + right) / 2, bottom + 13);
  ctx.textAlign = 'right';
  ctx.fillText('现在', right, bottom + 13);

  ctx.strokeStyle = '#1455d9';
  ctx.fillStyle = '#1455d9';
  ctx.lineWidth = 2;
  ctx.lineJoin = 'round';
  ctx.beginPath();
  let previousAt = -Infinity;
  for (const point of forceSamples) {
    const x = xAt(point.at);
    const y = yAt(point.force);
    if (point.breakBefore || point.at - previousAt >= FEEDBACK_MAX_AGE_MS) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
    previousAt = point.at;
  }
  ctx.stroke();
  const latest = forceSamples.at(-1);
  if (latest) {
    ctx.beginPath();
    ctx.arc(xAt(latest.at), yAt(latest.force), 3, 0, 2 * Math.PI);
    ctx.fill();
  }
}

function forceBarPercent(force) {
  if (force <= 50) return force / 50 * (100 / 3);
  if (force <= 80) return (1 + (force - 50) / 30) * (100 / 3);
  if (force <= 95) return (4 + (force - 80) / 15) * (100 / 6);
  return (5 + Math.min(1, (force - 95) / 55)) * (100 / 6);
}

function renderLiveForce(sample) {
  const now = performance.now();
  const hasSample = Number.isFinite(sample) && sample >= 0;
  const value = $('actualForceVal');
  const text = hasSample ? sample.toFixed(1) : '—';
  if (value.textContent !== text) value.textContent = text;
  const bar = $('actualForceBar');
  bar.value = hasSample ? forceBarPercent(sample) : 0;
  bar.setAttribute('aria-valuetext', hasSample ? `${text} N` : '暂无受力反馈');
  if (hasSample) forceSamples.push({ at: now, force: sample, breakBefore: forceGap });
  forceGap = !hasSample;
  drawForceChart(now);
}

function handleState(state) {
  lastStateAt = performance.now();
  streamControl = state.input_control || null;
  const traction = state.traction || {};
  const previousDirection = holdDirection;
  dataOnline = state.connected === true;
  simulation = state.simulation === true;
  const digitsEnabled = state.hold_input_mode === 'digits';
  if (universalDigits && !digitsEnabled) inputHold.reset();
  universalDigits = digitsEnabled;
  holdEnabled = traction.hold_to_move === true;
  calibrated = traction.calibrated === true;
  controllerReady = traction.ready === true;
  inputFeedbackHealthy = traction.hold_input_feedback_healthy !== false;
  reverseAvailable = traction.hold_reverse_available === true;
  tractionState = Number(traction.state || 0);
  stateMessage = String(traction.message || '');
  const direction = Number(traction.hold_direction);
  holdDirection = direction === 1 || direction === -1 ? direction : 0;
  if (dataOnline) robotWasConnected = true;

  if (previousDirection !== 0 && holdDirection === 0 && previousDirection === inputHold.direction()) {
    inputHold.stop();
  }
  inputHold.sync();
  updatePresence();
  renderConnection();

  const joints = state.fr5?.joint_position_deg;
  if (Array.isArray(joints) && joints.length === 6) {
    window.latestFR5Joints = joints;
    window.updateFR5Joints?.(joints);
  }
  const lockedDirection = Array.isArray(traction.locked_direction_base) && traction.direction_available
    ? traction.locked_direction_base : null;
  window.updateTractionDirection?.(dataOnline ? lockedDirection : null);

  const sample = dataOnline && stateMessage !== '等待新鲜力反馈' &&
    !['WRENCH_TIMEOUT', 'WRENCH_INVALID'].includes(traction.fault_code) ? traction.actual_force_n : null;
  if (simulation && Number.isFinite(state.simulation_position_mm)) {
    const previewTravel = $('previewTravel');
    if (previewTravel) previewTravel.textContent = state.simulation_position_mm.toFixed(1);
  }
  renderLiveForce(sample);
  renderTension(sample, traction.hold_rope_slack);
  $('directionState').textContent = !dataOnline ? '—' : tractionState === 3 ? '正在获取方向' :
    traction.direction_locked ? '已锁定' : traction.direction_available ? '方向可用' : '待确认';
  $('directionState').classList.toggle('following', dataOnline && tractionState === 3);
  const pedalStatus = $('pedalStatus');
  pedalStatus.hidden = !universalDigits && typeof state.pedal_connected !== 'boolean';
  pedalStatus.textContent = universalDigits ? '通用数字键 1 / 2' :
    state.pedal_connected ? '脚踏已连接' : '脚踏未连接';

  if (dataOnline) {
    let label = '等待牵引';
    if (tractionState === 9) {
      if (traction.manual_handoff_status === 2 && state.fr5?.robot_mode === 1) label = '已切回手动，故障待恢复';
      else {
        label = REASON_LABELS[traction.fault_code] || '设备故障';
        if (traction.manual_handoff_status === 1) label += ' · 等待安全切回手动';
      }
    }
    else if (tractionState === 10) label = '已急停';
    else if (!holdEnabled) label = '等待设备就绪';
    else if (isTeaching()) label = stateMessage || '实体拖动示教';
    else if (tractionState === 3 && holdDirection !== 0) label = '正在寻找牵引方向';
    else if (holdDirection !== 0) label = holdDirection > 0 ? '正在加力' : '正在减力';
    else if (!calibrated) label = '等待自动校准';
    else if (!controllerReady) label = stateMessage || '等待控制器确认';
    else if (/^(DIRECTION_SEARCH_|HOLD_(RECORD_UNAVAILABLE|FEEDBACK_LOST|INTENT_LOST|CONTROL_STALL|POSE_COMPENSATION_UNSUPPORTED|INPUT_TIMEOUT|PAGE_LINK_LOST|PEDAL_INTERRUPTED|PEDAL_DISCONNECTED|INPUT_CONFLICT)$)/
      .test(traction.stop_reason || '')) {
      label = simpleReason(traction.stop_reason);
    }
    currentWorkStatus = label;
    $('workStatus').classList.toggle('running', holdDirection !== 0);
  }
  applyPermissions();
}

function loseFeedback() {
  lastStateAt = -Infinity;
  dataOnline = false;
  renderLiveForce(null);
  renderTension();
  $('pedalStatus').hidden = true;
  stopLocalInput();
  renderConnection();
  applyPermissions();
}

function connectStateStream() {
  clearTimeout(reconnectHandle);
  const protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
  pageId = globalThis.crypto?.randomUUID?.();
  streamControl = null;
  echoedChallenge = 0;
  const page = pageId ? '&page_id=' + encodeURIComponent(pageId) : '';
  const socket = new WebSocket(protocol + '//' + location.host + '/ws?history=0' + page);
  stateSocket = socket;
  socket.onmessage = event => {
    if (socket === stateSocket) {
      try { handleState(JSON.parse(event.data)); }
      catch (_) { loseFeedback(); }
    }
  };
  socket.onclose = () => {
    if (socket !== stateSocket) return;
    loseFeedback();
    reconnectHandle = setTimeout(connectStateStream, 1000);
  };
}

for (const [id, direction] of Object.entries(HOLD_BUTTONS)) {
  const button = $(id);
  button.addEventListener('pointerdown', event => {
    if (event.button !== 0) return;
    event.preventDefault();
    try { button.setPointerCapture(event.pointerId); }
    catch (_) { inputHold.stop(); return; }
    inputHold.press('pointer:' + event.pointerId, direction);
  });
  button.addEventListener('lostpointercapture', event => inputHold.release('pointer:' + event.pointerId));
  button.addEventListener('contextmenu', event => event.preventDefault());
}
for (const name of ['pointerup', 'pointercancel']) {
  window.addEventListener(name, event => inputHold.release('pointer:' + event.pointerId), true);
}
window.addEventListener('keydown', event => {
  if (!universalDigits || event.isComposing) return;
  if (event.ctrlKey || event.altKey || event.metaKey || event.shiftKey) {
    inputHold.stop();
    return;
  }
  const direction = digitHoldDirection(event);
  if (!direction || event.target?.closest?.('input, textarea, select, [contenteditable]')) return;
  event.preventDefault();
  if (!event.repeat) inputHold.press('key:' + (event.code || event.key), direction);
  noteDigitEvent(event, event.repeat ? '系统重复' : '按下');
}, true);
window.addEventListener('keyup', event => {
  inputHold.release('key:' + (event.code || event.key));
  if (universalDigits && digitHoldDirection(event)) noteDigitEvent(event, '松开');
}, true);

// Offline observation only: never infer a hardware release from repeat characters.
function noteDigitEvent(event, edge) {
  if (!simulation) return;
  const output = $('digitEvent');
  if (output) output.textContent = (digitHoldDirection(event) > 0 ? '1' : '2') + ' · ' + edge;
}
window.addEventListener('blur', () => {
  pageInterrupted = true;
  stopLocalInput();
  applyPermissions();
});
window.addEventListener('focus', () => {
  pageInterrupted = false;
  applyPermissions();
  updatePresence();
});
window.addEventListener('pagehide', () => {
  pageInterrupted = true;
  stopLocalInput();
});
document.addEventListener('visibilitychange', () => {
  if (document.hidden) stopLocalInput();
  applyPermissions();
  updatePresence();
});
window.addEventListener('pageshow', event => {
  if (!event.persisted) return;
  pageInterrupted = false;
  updatePresence();
});

$('shutdownBtn').addEventListener('click', () => {
  if (shutdownPending) return;
  stopLocalInput();
  $('shutdownPrompt').textContent = '请确认绳带已松弛、没有牵引负载，并在关闭过程中保持无载。确认一次后系统自动停止、确认下使能并关闭。仍有负载请先解除。';
  $('confirmShutdownBtn').disabled = false;
  $('confirmShutdownBtn').textContent = '确认无负载并关闭';
  $('shutdownModal').classList.remove('hidden');
  applyPermissions();
});
$('cancelShutdownBtn').addEventListener('click', () => {
  if (shutdownPending) return;
  $('shutdownModal').classList.add('hidden');
  applyPermissions();
});
$('confirmShutdownBtn').addEventListener('click', shutdownProgram);
$('recoverBtn').addEventListener('click', recoverDevice);
$('settingsBtn').addEventListener('click', async () => {
  stopLocalInput();
  $('settingsModal').classList.remove('hidden');
  $('speedError').textContent = '';
  $('saveSpeedBtn').disabled = true;
  applyPermissions();
  try {
    const response = await fetch('/api/settings', { cache: 'no-store' });
    if (!response.ok) throw new Error('无法读取加减力参数');
    const settings = await response.json();
    $('holdSpeed').value = settings.hold_speed_mm_s;
    $('holdSlackForce').value = settings.hold_slack_force_n ?? '';
    $('holdDirectionLockForce').value = settings.hold_direction_lock_force_n ?? '';
    $('saveSpeedBtn').disabled = false;
  } catch (error) {
    $('speedError').textContent = simpleErrorMessage(error);
  }
});
$('speedForm').addEventListener('submit', async event => {
  event.preventDefault();
  const button = $('saveSpeedBtn');
  if (button.disabled || !['holdSpeed', 'holdSlackForce', 'holdDirectionLockForce']
    .every(id => $(id).reportValidity())) return;
  button.disabled = true;
  $('speedError').textContent = '';
  try {
    const speed = Number($('holdSpeed').value);
    const slack = Number($('holdSlackForce').value);
    const lock = Number($('holdDirectionLockForce').value);
    if (!(slack > 0 && lock > slack)) throw new Error('锁向阈值必须大于松绳阈值');
    await postJson('/api/settings/hold-speed', {
      hold_speed_mm_s: speed, hold_slack_force_n: slack, hold_direction_lock_force_n: lock
    });
    $('settingsModal').classList.add('hidden');
    toast('加减力参数已保存');
    applyPermissions();
    updatePresence();
  } catch (error) {
    $('speedError').textContent = simpleErrorMessage(error);
  } finally {
    button.disabled = false;
  }
});
$('prepareBtn').addEventListener('click', async () => {
  if ($('prepareBtn').disabled) return;
  calibrationPending = true;
  stopLocalInput();
  applyPermissions();
  try {
    await postJson('/api/traction/prepare');
    toast('重新校准完成');
  } catch (error) {
    toast(simpleErrorMessage(error));
  } finally {
    calibrationPending = false;
    applyPermissions();
  }
});
$('recordsBtn').addEventListener('click', () => {
  stopLocalInput();
  renderRecords();
  $('recordsModal').classList.remove('hidden');
  applyPermissions();
  void refreshHistory();
});
$('recordSearch').addEventListener('input', renderRecords);
$('recordStatusFilter').addEventListener('change', renderRecords);
$('exportBtn').addEventListener('click', exportRecords);
$('recordsBody').addEventListener('click', event => {
  const button = event.target.closest('[data-export-session]');
  if (button) exportSession(button.dataset.exportSession);
});
document.querySelectorAll('[data-close]').forEach(button => {
  button.addEventListener('click', () => {
    $(button.dataset.close).classList.add('hidden');
    applyPermissions();
  });
});

setInterval(() => {
  if ((dataOnline || !$('pedalStatus').hidden) && !freshState()) loseFeedback();
  updatePresence();
  applyPermissions();
}, 100);
setInterval(() => {
  void fetch('/api/traction/heartbeat', { method: 'POST', body: '{}' }).catch(() => {});
}, 500);
setInterval(() => {
  if (!$('recordsModal').classList.contains('hidden')) void refreshHistory();
}, 2000);
setInterval(() => {
  if (!dataOnline && forceSamples.length) drawForceChart();
}, 1000);
window.addEventListener('resize', () => drawForceChart());
drawForceChart();
applyPermissions();
connectStateStream();
