// 스텝 조그 + Hold-to-Run 연속 조그(80ms 하트비트 · 단조 seq) 서브모듈.
const $ = id => document.getElementById(id);

const STEPS = ['0.5', '1', '5', '10', '20', '50', '100'];
const ROT_STEPS = ['1', '5', '15', '30', '45'];
const HOLD_AXIS_MAP = {
  '+x': [6, +1], '-x': [6, -1],
  '+y': [7, +1], '-y': [7, -1],
  '+z': [8, +1], '-z': [8, -1],
  '+rx': [9, +1], '-rx': [9, -1],
  '+ry': [10, +1], '-ry': [10, -1],
  '+rz': [11, +1], '-rz': [11, -1],
};

function isEditingElement(el) {
  if (!el) return false;
  const tag = (el.tagName || '').toUpperCase();
  return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || el.isContentEditable;
}

export function initJog(safety, { onEstopKey, isManualTabActive }) {
  const modeSel = $('manual-jog-mode');
  const refSel = $('manual-coord-ref');
  const refLabel = $('manual-ref-label');
  const stepSel = $('manual-step');
  const stepValIn = $('manual-step-val');
  const rotSel = $('manual-rot-step');
  const rotValIn = $('manual-rot-val');
  const velIn = $('manual-vel');
  const kbBadge = $('manual-kb-badge');
  const jogBtns = Array.from(document.querySelectorAll('[data-jog]'));

  function bindPresetInput(sel, inp, presets, minV, maxV, fallback) {
    if (!sel || !inp) return;
    sel.onchange = () => {
      if (sel.value !== 'custom') {
        inp.value = sel.value;
      } else {
        inp.focus();
        inp.select();
      }
    };
    inp.oninput = () => {
      const v = Number(inp.value);
      if (!Number.isFinite(v)) return;
      const match = presets.find(p => Math.abs(Number(p) - v) < 1e-6);
      sel.value = match || 'custom';
    };
    inp.onblur = () => {
      const v = Number(inp.value);
      const clamped = Number.isFinite(v) ? Math.max(minV, Math.min(maxV, v)) : fallback;
      inp.value = String(clamped);
      const match = presets.find(p => Math.abs(Number(p) - clamped) < 1e-6);
      sel.value = match || 'custom';
    };
  }
  bindPresetInput(stepSel, stepValIn, STEPS, 0.1, 100.0, 5.0);
  bindPresetInput(rotSel, rotValIn, ROT_STEPS, 0.5, 45.0, 5.0);

  // 페이지 새로고침(F5) 후에도 단조 증가 유지
  let jogSeq = Math.floor(Date.now());
  let holdTimer = null;
  let holdActive = null;

  function isHoldMode() {
    return modeSel && modeSel.value === 'hold';
  }

  function updateRefLabel() {
    if (!refLabel) return;
    refLabel.textContent = refSel.value === 'tool' ? 'TCP(그리퍼) 좌표계' : 'Base(월드) 좌표계';
  }
  refSel.onchange = updateRefLabel;
  updateRefLabel();

  function sendStepAxis(axis) {
    if (!safety.isMotionReady()) return;
    const rawStep = Number(stepValIn ? stepValIn.value : stepSel.value);
    const step = Number.isFinite(rawStep) && rawStep > 0 ? Math.min(100.0, rawStep) : 5.0;
    const rawRot = Number(rotValIn ? rotValIn.value : rotSel.value);
    const rstep = Number.isFinite(rawRot) && rawRot > 0 ? Math.min(45.0, rawRot) : 5.0;
    const vel = Number(velIn.value) || 30.0;
    const coord_ref = refSel.value === 'tool' ? 'tool' : 'base';
    const p = { dx: 0, dy: 0, dz: 0, drx: 0, dry: 0, drz: 0, vel, coord_ref };
    if (axis === '+x') p.dx = step;
    else if (axis === '-x') p.dx = -step;
    else if (axis === '+y') p.dy = step;
    else if (axis === '-y') p.dy = -step;
    else if (axis === '+z') p.dz = step;
    else if (axis === '-z') p.dz = -step;
    else if (axis === '+rx') p.drx = rstep;
    else if (axis === '-rx') p.drx = -rstep;
    else if (axis === '+ry') p.dry = rstep;
    else if (axis === '-ry') p.dry = -rstep;
    else if (axis === '+rz') p.drz = rstep;
    else if (axis === '-rz') p.drz = -rstep;
    safety.callManual('step_jog', p);
  }

  function postJogHold(axisCode, refCode, speedPct, deadman) {
    jogSeq += 1;
    return fetch('/api/manual/jog_hold', {
      method: 'POST',
      headers: safety.headers({ 'Content-Type': 'application/json' }),
      body: JSON.stringify({
        axis: axisCode,
        ref: refCode,
        speed_pct: speedPct,
        deadman_pressed: Boolean(deadman),
        seq: jogSeq,
      }),
    }).catch(() => {});
  }

  function startHold(axisKey) {
    if (!safety.isMotionReady()) return;
    const entry = HOLD_AXIS_MAP[axisKey];
    if (!entry) return;
    stopHold();
    const [axisCode, sign] = entry;
    const refCode = refSel.value === 'tool' ? 1 : 0;
    // vel(mm/s)를 250 mm/s 기준 %로 환산 (최대 ±100%)
    const vel = Number(velIn.value) || 30.0;
    const pct = sign * Math.max(5.0, Math.min(100.0, (vel / 250.0) * 100.0));
    holdActive = { axisCode, refCode, pct };
    postJogHold(axisCode, refCode, pct, true);
    holdTimer = setInterval(() => {
      if (!holdActive || !safety.isMotionReady()) {
        stopHold();
        return;
      }
      postJogHold(holdActive.axisCode, holdActive.refCode, holdActive.pct, true);
    }, 80);
  }

  function stopHold() {
    if (holdTimer) {
      clearInterval(holdTimer);
      holdTimer = null;
    }
    if (holdActive) {
      const { axisCode, refCode } = holdActive;
      holdActive = null;
      postJogHold(axisCode, refCode, 0.0, false);
    }
  }

  for (const btn of jogBtns) {
    btn.onclick = () => {
      if (!isHoldMode()) sendStepAxis(btn.dataset.jog);
    };
    btn.onpointerdown = e => {
      if (!isHoldMode()) return;
      e.preventDefault();
      startHold(btn.dataset.jog);
    };
    btn.onpointerup = () => { if (isHoldMode()) stopHold(); };
    btn.onpointercancel = () => { if (isHoldMode()) stopHold(); };
    btn.onpointerleave = () => { if (isHoldMode()) stopHold(); };
  }

  window.addEventListener('blur', stopHold);
  document.addEventListener('visibilitychange', () => {
    if (document.visibilityState !== 'visible') stopHold();
  });

  function syncDisabled(motionOk, reason = '') {
    if (!motionOk) stopHold();
    const baseCtrls = [refSel, stepSel, stepValIn, rotSel, rotValIn, velIn, ...jogBtns].filter(Boolean);
    const controls = modeSel ? [modeSel, ...baseCtrls] : baseCtrls;
    for (const el of controls) {
      el.disabled = !motionOk;
      if (!motionOk && reason) el.title = `비활성: ${reason}`;
      else el.removeAttribute('title');
    }
    if (kbBadge) {
      kbBadge.textContent = motionOk ? '⌨ 키보드 활성 (왼손 WASD/QE/ZC · 오른손 IK/JL/UO · Space=E-STOP)' : '⌨ 키보드 대기';
      kbBadge.className = motionOk ? 'kb-badge on' : 'kb-badge';
    }
  }

  const KEY_MAP = {
    w: '+x', s: '-x', a: '+y', d: '-y', e: '+z', q: '-z',
    c: '+rz', z: '-rz',
    i: '+rx', k: '-rx', l: '+ry', j: '-ry', o: '+rz', u: '-rz',
  };

  document.addEventListener('keydown', e => {
    if (!isManualTabActive?.()) return;
    if (isEditingElement(document.activeElement)) return;
    if (e.ctrlKey || e.metaKey || e.altKey) return;

    if (e.code === 'Space') {
      if (e.repeat) return;
      e.preventDefault();
      stopHold();
      onEstopKey?.();
      return;
    }

    if (!safety.isMotionReady()) return;
    if (e.repeat) return;

    const k = e.key.toLowerCase();
    if (KEY_MAP[k]) {
      e.preventDefault();
      if (isHoldMode()) startHold(KEY_MAP[k]);
      else sendStepAxis(KEY_MAP[k]);
      return;
    }
    if (k === 'r' || k === 'g') {
      e.preventDefault();
      safety.callManual('gripper', { action: k === 'r' ? 'open' : 'close' });
      return;
    }
    if (k === '[' || k === ']') {
      e.preventDefault();
      const cur = Number(stepValIn ? stepValIn.value : stepSel.value) || 5.0;
      let idx = STEPS.findIndex(s => Number(s) >= cur - 1e-6);
      if (idx < 0) idx = STEPS.length - 1;
      const next = Math.max(0, Math.min(STEPS.length - 1, idx + (k === ']' ? 1 : -1)));
      stepSel.value = STEPS[next];
      if (stepValIn) stepValIn.value = STEPS[next];
      safety.setStatus(`조그 스텝: ${STEPS[next]} mm`, false);
      return;
    }
    if (k === '-' || k === '=') {
      e.preventDefault();
      const cur = Number(velIn.value) || 30;
      const next = Math.max(5, Math.min(100, cur + (k === '=' ? 10 : -10)));
      velIn.value = String(next);
      safety.setStatus(`조그 속도: ${next} mm/s`, false);
    }
  });

  document.addEventListener('keyup', e => {
    if (!isHoldMode()) return;
    const k = e.key.toLowerCase();
    if (KEY_MAP[k]) stopHold();
  });

  return { syncDisabled, stopHold };
}
