// Keep a single press alive. A release is independent of outstanding start/renew requests.
function createPressHold({ canStart, canContinue, send, makeId, onChange, onFailure,
  schedule = setInterval, unschedule = clearInterval }) {
  const down = new Set();
  let active = null;

  function stop() {
    if (!active) return;
    const released = active;
    active = null;
    unschedule(released.timer);
    void send('stop', 0, released.id).catch(() => {});
    onChange();
  }

  async function sendHeld(press, action) {
    if (active !== press || press.busy) return;
    if (!canContinue(press.direction)) {
      stop();
      return;
    }
    press.busy = true;
    try {
      const result = await send(action, press.direction, press.id);
      if (result?.holding === false && active === press) stop();
    } catch (error) {
      // A lost renewal response can be retried within the same server lease.
      // A rejected request and any failed start retire the press immediately.
      if (active === press && (action === 'start' || error.status !== undefined)) {
        stop();
        onFailure(error);
      }
    } finally {
      press.busy = false;
    }
  }

  function press(input, direction) {
    if (down.has(input)) return;
    down.add(input);
    if (down.size !== 1) {
      if (active?.direction !== direction) stop();
      return;
    }
    if (!canStart(direction)) return;
    const held = { input, direction, id: makeId(), busy: false, timer: null };
    active = held;
    held.timer = schedule(() => {
      if (active === held && !canContinue(held.direction)) stop();
      else void sendHeld(held, 'keepalive');
    }, 100);
    void sendHeld(held, 'start');
    onChange();
  }

  function release(input) {
    down.delete(input);
    if (active?.input === input) stop();
  }

  function sync() {
    if (active && !canContinue(active.direction)) stop();
  }

  function reset() {
    stop();
    down.clear();
  }

  function renewal() {
    return active && canContinue(active.direction)
      ? { press_id: active.id, direction: active.direction } : undefined;
  }

  return { press, release, stop, sync, reset, renewal, direction: () => active?.direction ?? 0 };
}

// Match what the input actually types; a NumLock-off End/Down is not a digit.
function digitHoldDirection(event) {
  if (event.key === '1') return 1;
  if (event.key === '2') return -1;
  if (event.key && event.key !== 'Unidentified') return 0;
  return event.code === 'Digit1' ? 1 : event.code === 'Digit2' ? -1 : 0;
}
