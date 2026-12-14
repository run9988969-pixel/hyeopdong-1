// 웹 HMI 수동 제어·안전 복구 패널 (안전정지 해제, 수직 후퇴, 홈 복귀, 스텝 조그, 그리퍼, 감사 로그).
const $ = id => document.getElementById(id);

export function initManual(control, { onNote }) {
  let writable = false;
  let armed = false;
  let busy = false;
  let lastState = null;
  let robotMode = null;   // 0=수동(직접교시), 1=자동
  let moving = false;
  let speedBusy = false;

  const armChk = $('manual-arm');
  const armHint = $('manual-arm-hint');
  const statusEl = $('manual-status');
  const resetBtn = $('manual-reset-safety');
  const retractBtn = $('manual-retract');
  const homeBtn = $('manual-home');
  const stepSel = $('manual-step');
  const rotSel = $('manual-rot-step');
  const velIn = $('manual-vel');
  const openBtn = $('manual-grip-open');
  const closeBtn = $('manual-grip-close');
  const auditList = $('audit-list');
  const modeNow = $('manual-mode-now');
  const modeManualBtn = $('manual-mode-manual');
  const modeAutoBtn = $('manual-mode-auto');
  const speedIn = $('manual-speed');
  const speedVal = $('manual-speed-val');
  const speedApply = $('manual-speed-apply');
  const speedNow = $('manual-speed-now');
  const jogBtns = Array.from(document.querySelectorAll('[data-jog]'));

  function setStatus(msg, isErr = false) {
    statusEl.textContent = msg;
    statusEl.className = isErr ? 'teach-status err' : 'teach-status';
  }

  function renderButtons() {
    armChk.disabled = !writable;
    if (!writable) armed = false;
    armChk.checked = armed;

    const active = writable && armed && !busy;
    const isSafeStopped = lastState === 3 || lastState === 5;
    // 안전정지 해제는 제어권만 있으면 (수동 활성화 전에도) 누를 수 있게 허용
    resetBtn.disabled = !(writable && !busy);
    resetBtn.classList.toggle('danger-pulse', writable && isSafeStopped);

    // 수동 모드(직접교시)에서는 PC에서 보내는 이동 명령을 막는다
    const motionOk = active && robotMode !== 0;
    for (const el of [retractBtn, homeBtn, stepSel, rotSel, velIn, ...jogBtns]) {
      el.disabled = !motionOk;
    }
    for (const el of [openBtn, closeBtn]) el.disabled = !active;

    modeManualBtn.disabled = !(active && robotMode !== 0 && !moving);
    modeAutoBtn.disabled = !(active && robotMode !== 1);
    modeManualBtn.classList.toggle('danger-pulse', robotMode === 0);
    modeNow.textContent = robotMode === 0 ? '수동 (직접교시 가능)' : robotMode === 1 ? '자동' : '확인 중';

    // 감속은 다른 명령 실행 중에도 할 수 있어야 하므로 busy와 무관
    speedIn.disabled = !writable;
    speedApply.disabled = !writable || speedBusy;

    if (!writable) {
      armHint.textContent = '상단 [제어권 획득] 후 사용할 수 있습니다.';
    } else if (!armed) {
      armHint.textContent = '실수 방지를 위해 [수동 제어 활성화]를 체크하면 조그·그리퍼·홈 버튼이 열립니다.';
    } else if (busy) {
      armHint.textContent = '로봇 명령 실행 중... (완료까지 대기)';
    } else {
      armHint.textContent = '수동 제어 활성 — 저속 1클릭 1스텝 이동 (위급 시 상단 E-STOP)';
    }
  }

  armChk.onchange = () => {
    armed = writable && armChk.checked;
    renderButtons();
  };

  async function callManual(endpoint, payload = {}) {
    if (!writable || busy) return;
    busy = true;
    renderButtons();
    try {
      const r = await fetch(`/api/manual/${endpoint}`, {
        method: 'POST',
        headers: control.headers({ 'Content-Type': 'application/json' }),
        body: JSON.stringify(payload),
      });
      const res = await r.json();
      const msg = res.message || res.error || (r.ok ? '완료' : '실패');
      setStatus(msg, !r.ok || !res.ok);
      onNote?.(msg, !r.ok || !res.ok);
    } catch (e) {
      const msg = `명령 전송 오류: ${e}`;
      setStatus(msg, true);
      onNote?.(msg, true);
    } finally {
      busy = false;
      renderButtons();
    }
  }

  resetBtn.onclick = () => {
    if (!window.confirm('충돌·장애물 원인을 확인하고 제거하셨습니까?\n안전정지(SAFE_STOP/SAFE_OFF) 리셋을 전송합니다.')) {
      return;
    }
    callManual('reset_safety');
  };

  retractBtn.onclick = () => {
    callManual('retract_z', { dz: 50.0, vel: Number(velIn.value) || 30.0 });
  };

  homeBtn.onclick = () => {
    if (!window.confirm('필요 시 수직 안전 후퇴 후 홈 위치(0,0,90,0,90,0)로 이동합니다. 진행할까요?')) {
      return;
    }
    callManual('move_home', { safe_z: 120.0, vel_j: 25.0 });
  };

  modeManualBtn.onclick = () => {
    if (!window.confirm('수동 모드로 바꿉니다.\n로봇 손목의 직접교시 버튼을 누른 채 손으로 끌 수 있고, 그동안 PC 조그·홈은 막힙니다.\n주변에 사람이 다칠 위험이 없는지 확인하셨습니까?')) {
      return;
    }
    callManual('robot_mode', { mode: 'manual' });
  };

  modeAutoBtn.onclick = () => {
    if (!window.confirm('자동 모드로 바꿉니다.\n직접교시 버튼에서 손을 떼고 로봇에서 떨어졌는지 확인하셨습니까?')) {
      return;
    }
    callManual('robot_mode', { mode: 'auto' });
  };

  speedIn.oninput = () => { speedVal.textContent = `${speedIn.value}%`; };

  speedApply.onclick = async () => {
    if (!writable || speedBusy) return;
    speedBusy = true;
    renderButtons();
    try {
      const r = await fetch('/api/manual/speed', {
        method: 'POST',
        headers: control.headers({ 'Content-Type': 'application/json' }),
        body: JSON.stringify({ percent: Number(speedIn.value) }),
      });
      const res = await r.json();
      const msg = res.message || res.error || (r.ok ? '완료' : '실패');
      setStatus(msg, !r.ok || !res.ok);
      onNote?.(msg, !r.ok || !res.ok);
    } catch (e) {
      setStatus(`명령 전송 오류: ${e}`, true);
    } finally {
      speedBusy = false;
      renderButtons();
    }
  };

  openBtn.onclick = () => callManual('gripper', { action: 'open' });
  closeBtn.onclick = () => callManual('gripper', { action: 'close' });

  for (const btn of jogBtns) {
    btn.onclick = () => {
      const axis = btn.dataset.jog;
      const step = Number(stepSel.value) || 5.0;
      const rstep = Number(rotSel.value) || 5.0;
      const vel = Number(velIn.value) || 30.0;
      const p = { dx: 0, dy: 0, dz: 0, drz: 0, vel };
      if (axis === '+x') p.dx = step;
      else if (axis === '-x') p.dx = -step;
      else if (axis === '+y') p.dy = step;
      else if (axis === '-y') p.dy = -step;
      else if (axis === '+z') p.dz = step;
      else if (axis === '-z') p.dz = -step;
      else if (axis === '+rz') p.drz = rstep;
      else if (axis === '-rz') p.drz = -rstep;
      callManual('step_jog', p);
    };
  }

  function renderAudit(entries) {
    const key = JSON.stringify(entries || []);
    if (renderAudit.key === key) return;
    renderAudit.key = key;
    if (!entries || !entries.length) {
      auditList.innerHTML = '<li class="audit-empty">아직 실행된 명령이 없습니다.</li>';
      return;
    }
    auditList.replaceChildren(...entries.map(e => {
      const li = document.createElement('li');
      const t = document.createElement('time');
      t.textContent = e.clock;
      const badge = document.createElement('span');
      badge.className = e.ok ? 'audit-ok' : 'audit-err';
      badge.textContent = e.ok ? '●' : '■';
      const msg = document.createElement('span');
      msg.textContent = `[${e.owner}] ${e.message}`;
      li.append(t, badge, msg);
      return li;
    }));
  }

  function setWritable(on) {
    writable = Boolean(on);
    if (!writable) armed = false;
    renderButtons();
  }

  function disarm() {
    armed = false;
    renderButtons();
  }

  function update(s) {
    if (!s) return;
    const prev = [lastState, robotMode, moving].join();
    lastState = s.state;
    robotMode = s.info?.mode ?? null;
    moving = Boolean(s.moving);
    if (prev !== [lastState, robotMode, moving].join()) renderButtons();
    const pct = s.operation?.speed_pct;
    speedNow.textContent = pct == null ? '미설정' : `${pct}%`;
    if (Array.isArray(s.audit)) renderAudit(s.audit);
  }

  renderButtons();
  return { setWritable, disarm, update };
}
