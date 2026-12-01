"""Check press timing and release with delayed requests, without a browser or robot."""

import unittest

from tests.test_ui_behavior import NODE, ROOT, run_node

HARNESS = r"""
const assert = require('node:assert/strict');
const calls = [];
let activeTimer, resolveStart;
let allowed = true, renewalError = null, errors = 0;
const control = createPressHold({
  canStart: () => allowed, canContinue: () => allowed, makeId: () => 'press-id',
  schedule(callback, delay) { assert.equal(delay, 100); activeTimer = callback; return 1; },
  unschedule() { activeTimer = null; },
  async send(action, direction, id) {
    calls.push([action, direction, id]);
    if (action === 'start') return new Promise(resolve => { resolveStart = resolve; });
    if (action === 'keepalive' && renewalError) throw renewalError;
  },
  onChange() {}, onFailure() { errors++; }
});
async function flush() { for (let i = 0; i < 6; i++) await Promise.resolve(); }
"""


@unittest.skipUnless(NODE, "node is required for press timing tests; set NODE_BINARY")
class PressTimingTest(unittest.TestCase):
    def run_press(self, javascript):
        source = (ROOT / "static/foot_pedal.js").read_text(encoding="utf-8")
        run_node(self, f"{source}\n{HARNESS}\n(async () => {{ {javascript} }})().catch(error => {{"
                       "console.error(error); process.exitCode = 1; });")

    def test_release_overtakes_pending_start_without_rearming(self):
        self.run_press(r"""
          control.press('left', 1);
          activeTimer();
          assert.equal(calls.length, 1);
          control.release('left');
          assert.deepEqual(calls, [['start', 1, 'press-id'], ['stop', 0, 'press-id']]);
          resolveStart();
          await flush();
          assert.equal(activeTimer, null);
          assert.equal(calls.length, 2);
        """)

    def test_two_held_inputs_stop_and_do_not_rearm_until_both_release(self):
        self.run_press(r"""
          control.press('left', 1);
          resolveStart();
          await flush();
          activeTimer();
          await flush();
          control.press('right', -1);
          assert.equal(calls.at(-1)[0], 'stop');
          control.release('left');
          control.press('right', -1);
          assert.equal(calls.length, 3);
          control.release('right');
          control.press('right', -1);
          assert.deepEqual(calls.at(-1), ['start', -1, 'press-id']);
        """)

    def test_renewal_rejected_never_reissues_start(self):
        self.run_press(r"""
          control.press('left', 1);
          resolveStart();
          await flush();
          renewalError = Object.assign(new Error('Input expired'), { status: 409 });
          activeTimer();
          await flush();
          assert.equal(errors, 1);
          assert.equal(activeTimer, null);
          assert.deepEqual(calls.map(c => c[0]), ['start', 'keepalive', 'stop']);
          control.press('left', 1);
          assert.equal(calls.length, 3);
        """)

    def test_transport_failure_retries_same_held_press(self):
        self.run_press(r"""
          control.press('left', 1);
          resolveStart();
          await flush();
          renewalError = new TypeError('Lost connection');
          activeTimer();
          await flush();
          renewalError = null;
          activeTimer();
          await flush();
          assert.equal(errors, 0);
          assert.deepEqual(calls.map(c => c[0]), ['start', 'keepalive', 'keepalive']);
          control.release('left');
          assert.equal(calls.at(-1)[0], 'stop');
        """)
