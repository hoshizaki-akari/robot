"""Exercise the real page scripts against fake browser feedback."""

import json
import os
import shutil
import subprocess
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NODE = os.environ.get("NODE_BINARY") or shutil.which("node")

HARNESS = r"""
const vm = require('node:vm');
const assert = require('node:assert/strict');
const elements = new Map();
const plot = [];
const canvasContext = {
  setTransform() {}, clearRect() { plot.length = 0; }, measureText(text) { return {width: text.length * 7}; },
  beginPath() {}, moveTo() { plot.push('move'); }, lineTo() { plot.push('line'); }, stroke() {},
  fillText(text) { plot.push(text); }, arc() {}, fill() {}
};
function element(id) {
  if (!elements.has(id)) elements.set(id, {
    max: 100, value: '', disabled: false, hidden: id === 'pedalStatus', textContent: '', title: '', listeners: {},
    attributes: {}, setAttribute(name, value) { this.attributes[name] = value; },
    classList: { values: new Set(), add(v) { this.values.add(v); },
      remove(v) { this.values.delete(v); },
      contains(v) { return this.values.has(v); },
      toggle(v, enabled) { if (enabled) this.values.add(v); else this.values.delete(v); } },
    addEventListener(name, handler) { this.listeners[name] = handler; },
    setPointerCapture(id) { this.capturedPointer = id; },
    reportValidity() { return true; }
  });
  if (id === 'forceCanvas') Object.assign(elements.get(id), {
    clientWidth: 350, clientHeight: 140, getContext() { return canvasContext; }
  });
  return elements.get(id);
}
const requestLog = [];
const socketLog = [];
const callbacks = new Map();
let now = 1000, next = 0;
function schedule(action, delay, repeat) {
  const id = ++next;
  callbacks.set(id, { action, delay, due: now + delay, repeat });
  return id;
}
async function flush() { for (let i = 0; i < 8; i++) await Promise.resolve(); }
async function advance(ms) {
  const end = now + ms;
  while (true) {
    const due = [...callbacks].filter(([, value]) => value.due <= end)
      .sort((a, b) => a[1].due - b[1].due)[0];
    if (!due) break;
    const [id, timer] = due;
    now = timer.due;
    if (timer.repeat) timer.due += timer.delay;
    else callbacks.delete(id);
    timer.action();
    await flush();
  }
  now = end;
  await flush();
}
const sandbox = {
  console, assert, requestLog, socketLog, plot, advance, flush, AbortController,
  pauseTimers: () => callbacks.clear(),
  Date: class extends Date { static now() { return now; } },
  performance: { now: () => now },
  document: { getElementById: element, hidden: false, hasFocus: () => true, listeners: {},
    addEventListener(name, handler) { this.listeners[name] = handler; },
    querySelectorAll: () => [] },
  window: { listeners: {}, addEventListener(name, handler) { this.listeners[name] = handler; } },
  location: { protocol: 'http:', host: 'localhost' },
  crypto: { randomUUID: () => '92a1728e-bafb-4514-af9d-07323dd347f4' },
  WebSocket: class {
    constructor(url) { this.url = url; this.readyState = 1; }
    send(message) { socketLog.push(JSON.parse(message)); }
  },
  setInterval: (action, delay) => schedule(action, delay, true),
  setTimeout: (action, delay) => schedule(action, delay, false),
  clearTimeout: id => callbacks.delete(id), clearInterval: id => callbacks.delete(id),
  fetch: async (url, options) => {
    requestLog.push({ url, options });
    return { ok: true, json: async () => ({ success: true, summaries: [] }) };
  }
};
vm.createContext(sandbox);
vm.runInContext(SOURCE, sandbox);
vm.runInContext('(async () => { ' + TEST + '\n})()', sandbox).catch(error => {
  console.error(error);
  process.exitCode = 1;
});
"""

FIXTURE = r"""
const ready = { hold_to_move: true, hold_direction: 0, hold_reverse_available: true,
  calibrated: true, ready: true, state: 1 };
function feedback(set = {}, page = {}) { handleState({
  connected: true, ...page, traction: { ...ready, ...set } }); }
async function readyFeedback(set = {}) { feedback(set); await flush(); }
function pointer(id, button = 0) { return { pointerId: id, button, preventDefault() {} }; }
function holdCalls() {
  return requestLog.filter(call => call.url === '/api/traction/hold')
    .map(call => JSON.parse(call.options.body));
}
function presenceCalls() {
  return requestLog.filter(call => call.url === '/api/traction/pedal-presence')
    .map(call => JSON.parse(call.options.body));
}
"""


def run_node(test, script):
    result = subprocess.run(
        [NODE, "-"], input=script, text=True, capture_output=True, timeout=15, check=False
    )
    test.assertEqual(result.returncode, 0, f"{result.stdout}\n{result.stderr}")


def run_page(test, javascript):
    source = "\n".join(
        (ROOT / "static" / file).read_text(encoding="utf-8")
        for file in ("foot_pedal.js", "090105.js")
    )
    run_node(test, f"const SOURCE = {json.dumps(source)};\n"
                   f"const TEST = {json.dumps(FIXTURE + javascript)};\n{HARNESS}")


@unittest.skipUnless(NODE, "node is required for browser state tests; set NODE_BINARY")
class UiBehaviorTest(unittest.TestCase):
    def test_shutdown_refusal_keeps_the_reason_visible_and_requires_new_consent(self):
        run_page(self, r"""
          $('shutdownBtn').listeners.click();
          let attempts = 0;
          fetch = async () => {
            attempts++;
            return {ok:false, status:409, json:async () => ({detail:'无法验证无载'})};
          };
          await $('confirmShutdownBtn').listeners.click();
          assert.equal(attempts, 1);
          assert.equal($('shutdownModal').classList.contains('hidden'), false);
          assert.ok($('shutdownPrompt').textContent.includes('无法验证无载'));
          assert.equal($('confirmShutdownBtn').disabled, false);
          $('cancelShutdownBtn').listeners.click();
          assert.equal($('shutdownModal').classList.contains('hidden'), true);
        """)


    def test_pose_estimate_updates_rope_state_at_rest_and_during_motion(self):
        run_page(self, r"""
          const supported = {pose_compensation_enabled: true, pose_compensation_supported: true};
          const estimate = {...supported, pose_compensation_supported: false};
          feedback({...estimate, actual_force_n: 0.4}, {simulation: true});
          assert.equal($('tensionState').textContent, '松弛');
          assert.equal(canStart(1), true);
          assert.equal($('actualForceVal').textContent, '0.4');
          feedback({...estimate, actual_force_n: 4.3, hold_direction: 1});
          assert.equal($('tensionState').textContent, '张紧');
          assert.equal($('actualForceVal').textContent, '4.3');
          feedback({...estimate, actual_force_n: 0.4});
          assert.equal($('tensionState').textContent, '松弛');
          assert.equal($('actualForceVal').textContent, '0.4');
          feedback({...estimate, actual_force_n: 1.1});
          assert.equal($('tensionState').textContent, '张紧');
          await advance(400);
          assert.equal($('tensionState').textContent, '—');
          assert.equal($('actualForceVal').textContent, '—');
          feedback({...supported, actual_force_n: 0.4});
          assert.equal($('tensionState').textContent, '松弛');
        """)

    def test_pedal_status_is_independent_of_robot_connection_and_expires(self):
        run_page(self, r"""
          feedback({}, { connected: false, pedal_connected: true });
          assert.equal($('pedalStatus').hidden, false);
          assert.equal($('pedalStatus').textContent, '脚踏已连接');
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'true');
          await advance(400);
          assert.equal($('pedalStatus').hidden, true);
          feedback({}, { connected: false, pedal_connected: false });
          assert.equal($('pedalStatus').hidden, false);
          assert.equal($('pedalStatus').textContent, '脚踏未连接');
        """)

    def test_controls_wait_for_new_ready_telemetry(self):
        run_page(self, r"""
          assert.equal(sessionUser.role, '本地操作');
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'true');
          feedback({ hold_to_move: false });
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'true');
          feedback({ ready: false });
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'true');
          await readyFeedback();
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'false');
          assert.equal($('decreaseBtn').attributes['aria-disabled'], 'false');
          assert.equal($('workStatus').textContent, '等待牵引');
          feedback({}, { connected: false });
          assert.equal($('workStatus').textContent, '机械臂连接中断');
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'true');
        """)

    def test_live_force_updates_at_rest_and_during_motion_without_gating_controls(self):
        run_page(self, r"""
          await readyFeedback({ actual_force_n: 8.0, hold_reverse_available: false });
          assert.equal($('actualForceVal').textContent, '8.0');
          assert.equal($('decreaseBtn').attributes['aria-disabled'], 'true');
          feedback({ hold_direction: 1, state: 3, actual_force_n: 1.05 });
          assert.equal($('workStatus').textContent, '正在寻找牵引方向');
          assert.equal($('actualForceVal').textContent, '1.1');
          feedback({ hold_direction: -1, state: 7, actual_force_n: 105.5 });
          assert.equal($('actualForceVal').textContent, '105.5');
          assert.ok(plot.includes('200 N'));
          feedback({ actual_force_n: 110.2, state: 11 });
          assert.equal($('actualForceVal').textContent, '110.2');
          await readyFeedback({ actual_force_n: 105.5 });
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'false');
          feedback({ actual_force_n: 4 });
          assert.equal($('workStatus').textContent, '等待牵引');
          assert.equal($('actualForceVal').textContent, '4.0');
          assert.equal(holdCalls().length, 0);
        """)

    def test_force_chart_breaks_on_missing_feedback_and_ages_out_old_samples(self):
        run_page(self, r"""
          feedback({ actual_force_n: 5 });
          await advance(100);
          feedback({ actual_force_n: 6 });
          assert.equal(plot.slice(-2).join(','), 'move,line');
          await advance(100);
          feedback({ actual_force_n: 6, message: '等待新鲜力反馈' });
          assert.equal($('actualForceVal').textContent, '—');
          await advance(100);
          feedback({ actual_force_n: 7 });
          assert.equal(plot.slice(-3).join(','), 'move,line,move');
          feedback({ actual_force_n: 7 }, { connected: false });
          assert.equal($('actualForceVal').textContent, '—');
          await advance(61_000);
          assert.equal(forceSamples.length, 0);
          assert.ok(plot.includes('现在'));
        """)

    def test_force_bar_uses_four_segments_and_saturates_at_150_n(self):
        run_page(self, r"""
          const bar = $('actualForceBar');
          for (const [force, fill] of [[0, 0], [25, 1/6], [50, 1/3], [65, 1/2], [80, 2/3],
            [87.5, 3/4], [95, 5/6], [100, 28/33], [122.5, 11/12], [150, 1], [180, 1]]) {
            feedback({ actual_force_n: force });
            assert.ok(Math.abs(bar.value - fill * 100) < 1e-9, force + ' N');
            assert.equal($('actualForceVal').textContent, force.toFixed(1));
          }
          assert.equal(bar.attributes['aria-valuetext'], '180.0 N');
          feedback({}, { connected: false });
          assert.equal(bar.value, 0);
          assert.equal(bar.attributes['aria-valuetext'], '暂无受力反馈');
          assert.equal(holdCalls().length, 0);
        """)

    def test_button_renews_only_while_pressed_and_releases_outside(self):
        run_page(self, r"""
          await readyFeedback();
          $('increaseBtn').listeners.pointerdown(pointer(1));
          assert.equal($('increaseBtn').capturedPointer, 1);
          await advance(100);
          assert.equal(holdCalls().length, 2);
          const [start, renewal] = holdCalls();
          assert.equal(start.action, 'start');
          assert.equal(start.direction, 1);
          assert.equal(start.page_id, pageId);
          assert.equal(renewal.action, 'keepalive');
          assert.equal(renewal.press_id, start.press_id);
          assert.equal(renewal.sent_at_ms - start.sent_at_ms, 100);
          window.listeners.pointerup(pointer(1));
          await advance(120);
          const stop = holdCalls().at(-1);
          assert.equal(stop.action, 'stop');
          assert.equal(stop.direction, 0);
          assert.equal(stop.press_id, start.press_id);
          assert.equal(holdCalls().length, 3);
        """)

    def test_idle_after_forward_motion_allows_reverse_on_new_press(self):
        run_page(self, r"""
          await readyFeedback();
          $('increaseBtn').listeners.pointerdown(pointer(1));
          await flush();
          feedback({ hold_direction: 1, state: 6 });
          window.listeners.pointerup(pointer(1));
          feedback();
          assert.equal($('workStatus').textContent, '等待牵引');
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'false');
          assert.equal($('decreaseBtn').attributes['aria-disabled'], 'false');
          assert.equal(holdCalls().at(-1).action, 'stop');
          $('decreaseBtn').listeners.pointerdown(pointer(2));
          assert.equal(holdCalls().at(-1).action, 'start');
          assert.equal(holdCalls().at(-1).direction, -1);
        """)

    def test_stale_or_disconnected_feedback_stops_without_rearming(self):
        run_page(self, r"""
          await readyFeedback();
          $('increaseBtn').listeners.pointerdown(pointer(1));
          await advance(400);
          assert.equal(holdCalls().at(-1).action, 'stop');
          const count = holdCalls().length;
          feedback();
          await advance(200);
          assert.equal(holdCalls().length, count);
          window.listeners.pointerup(pointer(1));
          $('increaseBtn').listeners.pointerdown(pointer(2));
          assert.equal(holdCalls().at(-1).action, 'start');
          stateSocket.onclose();
          assert.equal(holdCalls().at(-1).action, 'stop');
        """)

    def test_focus_and_modal_presence_are_revoked_in_order(self):
        run_page(self, r"""
          feedback();
          await flush();
          assert.equal(presenceCalls().at(-1).visible, true);
          const old = presenceCalls().at(-1);
          $('decreaseBtn').listeners.pointerdown(pointer(1));
          window.listeners.blur();
          assert.equal(holdCalls().at(-1).action, 'stop');
          const off = presenceCalls().at(-1);
          assert.equal(off.visible, false);
          assert.equal(off.sequence, old.sequence + 1);
          assert.equal(off.page_id, old.page_id);
          assert.equal(requestLog.at(-1).options.keepalive, true);
          assert.equal($('workStatus').textContent, '请返回工作站页面');
          document.hidden = true;
          document.listeners.visibilitychange();
          document.hidden = false;
          document.listeners.visibilitychange();
          await flush();
          assert.equal(presenceCalls().at(-1).visible, false);
          window.listeners.focus();
          await advance(100);
          assert.equal(presenceCalls().at(-1).visible, true);
          assert.equal(holdCalls().length, 2);
          $('recordsBtn').listeners.click();
          assert.equal(presenceCalls().at(-1).visible, false);
        """)

    def test_teach_exit_keeps_page_lease_and_accepts_a_new_press_when_ready(self):
        run_page(self, r"""
          await readyFeedback();
          $('increaseBtn').listeners.pointerdown(pointer(1));
          feedback({ ready: false, message: '实体拖动示教中' });
          assert.equal(holdCalls().at(-1).action, 'stop');
          for (let i = 0; i < 5; i++) {
            await advance(100);
            feedback({ ready: false, message: '等待示教退出后的静止反馈' });
            assert.equal($('increaseBtn').attributes['aria-disabled'], 'true');
          }
          assert.ok(presenceCalls().length > 3);
          assert.ok(presenceCalls().every(call => call.visible));
          feedback({ hold_reverse_available: false });
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'false');
          assert.equal($('decreaseBtn').attributes['aria-disabled'], 'true');
          assert.equal(holdCalls().length, 2);
          window.listeners.pointerup(pointer(1));
          $('increaseBtn').listeners.pointerdown(pointer(2));
          assert.equal(holdCalls().at(-1).action, 'start');
        """)

    def test_control_stall_keeps_motion_blocked_until_fresh_ready_feedback(self):
        run_page(self, r"""
          await readyFeedback();
          $('decreaseBtn').listeners.pointerdown(pointer(1));
          feedback({ ready: false, state: 7, hold_direction: -1 });
          for (let i = 0; i < 6; i++) {
            feedback({}, { connected: false });
            await advance(100);
            assert.equal($('decreaseBtn').attributes['aria-disabled'], 'true');
          }
          assert.equal(holdCalls().at(-1).action, 'stop');
          assert.ok(presenceCalls().every(call => call.visible));
          feedback({ ready: false, stop_reason: 'HOLD_CONTROL_STALL', message: '正在确认伺服停止' });
          assert.equal($('decreaseBtn').attributes['aria-disabled'], 'true');
          feedback({ stop_reason: 'HOLD_CONTROL_STALL' });
          assert.equal($('decreaseBtn').attributes['aria-disabled'], 'false');
          assert.equal(holdCalls().length, 2);
          window.listeners.pointerup(pointer(1));
          $('decreaseBtn').listeners.pointerdown(pointer(2));
          assert.equal(holdCalls().at(-1).direction, -1);
        """)

    def test_ready_page_renews_from_feedback_even_if_focus_probe_is_false(self):
        run_page(self, r"""
          document.hasFocus = () => false;
          feedback();
          assert.equal($('workStatus').textContent, '正在确认操作页面');
          await flush();
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'false');
          assert.equal($('workStatus').textContent, '等待牵引');
          pauseTimers();
          await advance(50);
          const requests = presenceCalls().length;
          feedback();
          assert.equal(presenceCalls().length, requests);
          await advance(100);
          feedback();
          await flush();
          assert.equal(presenceCalls().length, requests + 1);
          assert.equal($('decreaseBtn').attributes['aria-disabled'], 'false');
        """)

    def test_legacy_device_mode_ignores_web_digits_and_preview_digits_do_not_repeat(self):
        run_page(self, r"""
          const key = { code: 'Digit1', repeat: false, preventDefault() {} };
          await readyFeedback();
          window.listeners.keydown(key);
          assert.equal(holdCalls().length, 0);
          const acknowledged = presenceCalls().length;
          feedback({}, { simulation: true, hold_input_mode: "digits" });
          window.listeners.keydown(key);
          window.listeners.keydown({ ...key, repeat: true });
          assert.equal(holdCalls().length, 1);
          window.listeners.keyup(key);
          assert.equal(holdCalls().at(-1).action, 'stop');
          await advance(100);
          assert.equal(presenceCalls().length, acknowledged);
        """)

    def test_universal_keys_route_through_existing_hold_without_device_or_simulation(self):
        run_page(self, r"""
          feedback({}, { hold_input_mode: 'digits' }); await flush();
          assert.equal($('pedalStatus').textContent, '通用数字键 1 / 2');
          const k = (key, code, more={}) => ({key, code, preventDefault(){}, ...more});
          const down = key => window.listeners.keydown(key);
          const up = key => window.listeners.keyup(key);
          down(k('End','Numpad1')); down(k('F1','F1'));
          assert.equal(holdCalls().length,0);
          const one=k('1','Digit1'), two=k('2','Numpad2');
          down(one); down({...one,repeat:true}); await flush();
          assert.equal(JSON.stringify(holdCalls().map(s=>[s.action,s.direction])), JSON.stringify([['start',1]]));
          down(two); up(two); up(one); await flush();
          assert.equal(holdCalls().at(-1).action,'stop');
          down(two); up(k('ArrowDown','Numpad2')); await flush();
          assert.equal(JSON.stringify(holdCalls().slice(-2).map(s=>[s.action,s.direction])), JSON.stringify([['start',-1],['stop',0]]));
          down(one); await flush(); window.listeners.blur(); await flush();
          assert.equal(holdCalls().at(-1).action,'stop');
        """)

    def test_calibration_and_recovery_leave_movement_to_new_press(self):
        run_page(self, r"""
          await readyFeedback();
          await $('prepareBtn').listeners.click();
          assert.equal(requestLog.at(-1).url, '/api/traction/prepare');
          feedback({ state: 9, ready: false });
          assert.equal($('recoverBtn').classList.values.has('slot-hidden'), false);
          await $('recoverBtn').listeners.click();
          assert.equal(requestLog.at(-1).url, '/api/traction/emergency-recover');
          assert.equal(holdCalls().length, 0);
        """)

    def test_start_waits_for_presence_and_recovers_after_a_missing_reply(self):
        run_page(self, r"""
          const send = fetch;
          let dropped = false;
          globalThis.fetch = (url, options) => {
            if (url === '/api/traction/pedal-presence' && !dropped) {
              dropped = true;
              return new Promise((_, reject) => options.signal.addEventListener('abort',
                () => reject(new Error('request deadline')), { once: true }));
            }
            return send(url, options);
          };
          feedback();
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'true');
          $('increaseBtn').listeners.pointerdown(pointer(1));
          assert.equal(holdCalls().length, 0);
          await advance(220);
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'false');
          assert.equal(holdCalls().length, 0);
          window.listeners.pointerup(pointer(1));
          $('increaseBtn').listeners.pointerdown(pointer(2));
          assert.equal(holdCalls().at(-1).action, 'start');
        """)

    def test_stream_control_stays_available_without_http_renewals(self):
        run_page(self, r"""
          assert.ok(stateSocket.url.includes('page_id='));
          feedback({}, { input_control: { challenge: 1, epoch: 0 } });
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'true');
          assert.equal(socketLog.at(-1).visible, true);
          for (let challenge = 2; challenge <= 12; challenge++) {
            feedback({}, { input_control: { challenge, epoch: 1 } });
            await advance(100);
            assert.equal($('increaseBtn').attributes['aria-disabled'], 'false');
            assert.equal($('workStatus').textContent, '等待牵引');
          }
          assert.equal(presenceCalls().length, 0);
          $('increaseBtn').listeners.pointerdown(pointer(1));
          assert.equal(holdCalls().at(-1).stream_challenge, 12);
          feedback({}, { input_control: { challenge: 13, epoch: 1 } });
          assert.equal(socketLog.at(-1).held.press_id, holdCalls().at(-1).press_id);
          assert.equal(socketLog.at(-1).held.direction, 1);
          window.listeners.blur();
          assert.equal(socketLog.at(-1).visible, false);
          assert.equal(holdCalls().at(-1).action, 'stop');
          window.listeners.focus();
          feedback({}, { input_control: { challenge: 13, epoch: 1 } });
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'true');
          feedback({}, { input_control: { challenge: 14, epoch: 2 } });
          assert.equal($('increaseBtn').attributes['aria-disabled'], 'false');
          assert.equal(holdCalls().length, 2);
        """)

    def test_completed_search_renewal_is_quiet_and_new_press_works(self):
        run_page(self, r"""
          const send = fetch;
          globalThis.fetch = (url, options) => {
            if (url === '/api/traction/hold' && JSON.parse(options.body).action === 'keepalive') {
              requestLog.push({url, options});
              return Promise.resolve({ok: true, json: async () => ({success: true, holding: false})});
            }
            return send(url, options);
          };
          await readyFeedback();
          $('increaseBtn').listeners.pointerdown(pointer(1));
          await flush();
          await advance(100);
          assert.equal(holdCalls().at(-1).action, 'stop');
          assert.equal($('toast').classList.contains('show'), false);
          window.listeners.pointerup(pointer(1));
          feedback({ stop_reason: 'DIRECTION_SEARCH_NO_FORCE' });
          $('increaseBtn').listeners.pointerdown(pointer(2));
          assert.equal(holdCalls().at(-1).action, 'start');
        """)

    def test_settings_modal_loads_and_saves_speed_and_thresholds(self):
        run_page(self, r"""
          const send = fetch;
          globalThis.fetch = (url, options) => url === '/api/settings'
            ? Promise.resolve({ok: true, json: async () => ({
                hold_speed_mm_s: 25, hold_slack_force_n: 5, hold_direction_lock_force_n: 8
              })})
            : send(url, options);
          await $('settingsBtn').listeners.click();
          assert.equal($('holdSpeed').value, 25);
          $('holdSpeed').value = '17.5';
          await $('speedForm').listeners.submit({preventDefault() {}});
          const saved = requestLog.find(call => call.url === '/api/settings/hold-speed');
          assert.deepEqual(JSON.parse(saved.options.body), {
            hold_speed_mm_s: 17.5, hold_slack_force_n: 5, hold_direction_lock_force_n: 8
          });
          assert.equal($('settingsModal').classList.contains('hidden'), true);
        """)

    def test_history_is_loaded_only_when_opened(self):
        run_page(self, r"""
          $('recordsModal').classList.add('hidden');
          const calls = () => requestLog.filter(call => call.url === '/api/traction/history');
          await advance(2100);
          assert.equal(calls().length, 0);
          $('recordsBtn').listeners.click();
          await flush();
          assert.equal(calls().length, 1);
          assert.ok(stateSocket);
        """)


if __name__ == "__main__":
    unittest.main()
