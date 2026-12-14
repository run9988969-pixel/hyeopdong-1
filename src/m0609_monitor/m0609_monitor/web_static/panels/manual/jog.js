// 스텝 조그 서브모듈: Base(월드) / TCP(그리퍼) 좌표계 전환 + 버튼 조그 + 키보드 조그(반복 입력 차단).
const $ = id => document.getElementById(id);

const STEPS = ['1', '5', '20', '50'];

function isEditingElement(el) {
  if (!el) return false;
  const tag = (el.tagName || '').toUpperCase();
  return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || el.isContentEditable;
}

export function initJog(safety, { onEstopKey, isManualTabActive }) {
  const refSel = $('manual-coord-ref');
  const refLabel = $('manual-ref-label');
  const stepSel = $('manual-step');
  const rotSel = $('manual-rot-step');
  const velIn = $('manual-vel');
  const kbBadge = $('manual-kb-badge');
  const jogBtns = Array.from(document.querySelectorAll('[data-jog]'));

  function updateRefLabel() {
    if (!refLabel) return;
    refLabel.textContent = refSel.value === 'tool' ? 'TCP(그리퍼) 좌표계' : 'Base(월드) 좌표계';
  }
  refSel.onchange = updateRefLabel;
  updateRefLabel();

  function sendAxis(axis) {
    if (!safety.isMotionReady()) return;
    const step = Number(stepSel.value) || 5.0;
    const rstep = Number(rotSel.value) || 5.0;
    const vel = Number(velIn.value) || 30.0;
    const coord_ref = refSel.value === 'tool' ? 'tool' : 'base';
    const p = { dx: 0, dy: 0, dz: 0, drz: 0, vel, coord_ref };
    if (axis === '+x') p.dx = step;
    else if (axis === '-x') p.dx = -step;
    else if (axis === '+y') p.dy = step;
    else if (axis === '-y') p.dy = -step;
    else if (axis === '+z') p.dz = step;
    else if (axis === '-z') p.dz = -step;
    else if (axis === '+rz') p.drz = rstep;
    else if (axis === '-rz') p.drz = -rstep;
    safety.callManual('step_jog', p);
  }

  for (const btn of jogBtns) {
    btn.onclick = () => sendAxis(btn.dataset.jog);
  }

  function syncDisabled(motionOk, reason = '') {
    for (const el of [refSel, stepSel, rotSel, velIn, ...jogBtns]) {
      el.disabled = !motionOk;
      if (!motionOk && reason) el.title = `비활성: ${reason}`;
      else el.removeAttribute('title');
    }
    if (kbBadge) {
      kbBadge.textContent = motionOk ? '⌨ 키보드 활성 (WASD/QE/ZC · R/G 그리퍼 · Space=E-STOP)' : '⌨ 키보드 대기';
      kbBadge.className = motionOk ? 'kb-badge on' : 'kb-badge';
    }
  }

  // 안전 키보드 조그: 수동 제어·티칭 탭 활성 + [수동 제어 활성화] ON + 입력창 포커스 없음 + e.repeat 무시!
  document.addEventListener('keydown', e => {
    if (!isManualTabActive?.()) return;
    if (isEditingElement(document.activeElement)) return;
    if (e.ctrlKey || e.metaKey || e.altKey) return;

    // Space는 수동 활성화 여부와 무관하게 비상정지 단축키(반복 무시)
    if (e.code === 'Space') {
      if (e.repeat) return;
      e.preventDefault();
      onEstopKey?.();
      return;
    }

    if (!safety.isMotionReady()) return;
    if (e.repeat) return;   // 꾹 누름 큐잉 사고 원천 차단

    const k = e.key.toLowerCase();
    const map = { w: '+x', s: '-x', a: '+y', d: '-y', e: '+z', q: '-z', c: '+rz', z: '-rz' };
    if (map[k]) {
      e.preventDefault();
      sendAxis(map[k]);
      return;
    }
    if (k === 'r' || k === 'g') {
      e.preventDefault();
      safety.callManual('gripper', { action: k === 'r' ? 'open' : 'close' });
      return;
    }
    if (k === '[' || k === ']') {
      e.preventDefault();
      const idx = STEPS.indexOf(stepSel.value);
      const next = Math.max(0, Math.min(STEPS.length - 1, (idx < 0 ? 1 : idx) + (k === ']' ? 1 : -1)));
      stepSel.value = STEPS[next];
      safety.setStatus(`조그 스텝: ${stepSel.value} mm`, false);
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

  return { syncDisabled };
}
