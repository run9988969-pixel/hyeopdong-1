// 수동 제어·안전 복구 서브모듈: 상태 배지, E-STOP 해제, 안전정지·서보 리셋, SS1 서보 차단, 모드/속도, 후퇴/홈, 그리퍼.
const $ = id => document.getElementById(id);

export function initSafety(control, { onNote, onRender }) {
  let writable = false;
  let armed = false;
  let busy = false;
  let lastState = null;
  let robotMode = null;   // 0=직접교시(손 조작), 1=PC 원격제어
  let moving = false;
  let speedBusy = false;
  let estopLatched = false;
  let opMode = 'manual';
  let packmlState = 'IDLE';
  let safeHomeOk = true;

  const armChk = $('manual-arm');
  const armHint = $('manual-arm-hint');
  const statusEl = $('manual-status');
  const clearEstopBtn = $('manual-clear-estop');
  const resetBtn = $('manual-reset-safety');
  const servoOffBtn = $('manual-servo-off');
  const retractBtn = $('manual-retract');
  const homeBtn = $('manual-home');
  const exitRecBtn = $('manual-exit-recovery');
  const openBtn = $('manual-grip-open');
  const closeBtn = $('manual-grip-close');
  const modeNow = $('manual-mode-now');
  const modeManualBtn = $('manual-mode-manual');
  const modeAutoBtn = $('manual-mode-auto');
  const speedIn = $('manual-speed');
  const speedVal = $('manual-speed-val');
  const speedApply = $('manual-speed-apply');
  const speedNow = $('manual-speed-now');
  const badgePackml = $('badge-packml');
  const badgeEstop = $('badge-estop');
  const badgeServo = $('badge-servo');
  const badgeHwMode = $('badge-hwmode');
  const reasonRec = $('lock-reason-recovery');
  const reasonMode = $('lock-reason-mode');
  const reasonJog = $('lock-reason-jog');

  function setStatus(msg, isErr = false) {
    statusEl.textContent = msg;
    statusEl.className = isErr ? 'teach-status err' : 'teach-status';
  }

  function setBadge(el, text, level) {
    if (!el) return;
    el.querySelector('b').textContent = text;
    el.className = `sbadge ${level}`;
  }

  function renderBadges() {
    const pLv = (packmlState === 'ABORTED' || packmlState === 'ABORTING') ? 'stop'
      : (packmlState === 'MANUAL_RECOVERY' || packmlState === 'HELD' || packmlState === 'CLEARING') ? 'warn'
      : packmlState === 'EXECUTE' ? 'info' : 'ok';
    setBadge(badgePackml, packmlState, pLv);
    setBadge(badgeEstop, estopLatched ? '잠금 중' : '정상 (해제)', estopLatched ? 'stop' : 'ok');
    if (lastState === 3) setBadge(badgeServo, '서보 OFF (SS1)', 'stop');
    else if (lastState === 9) setBadge(badgeServo, '안전정지2 (한계위반)', 'stop');
    else if (lastState === 10) setBadge(badgeServo, '서보OFF2 (한계위반)', 'stop');
    else if (lastState === 8) setBadge(badgeServo, '복구모드 (RECOVERY)', 'warn');
    else if (lastState === 5 || lastState === 6) setBadge(badgeServo, '안전/비상 정지', 'stop');
    else if (lastState === null) setBadge(badgeServo, '확인 중', 'dim');
    else setBadge(badgeServo, '서보 ON', 'ok');
    if (robotMode === 0) setBadge(badgeHwMode, '직접교시 (손)', 'warn');
    else if (robotMode === 1) setBadge(badgeHwMode, 'PC 원격제어', 'info');
    else setBadge(badgeHwMode, '확인 중', 'dim');
  }

  function isMotionReady() {
    const blocked = estopLatched || opMode === 'auto';
    return writable && armed && !busy && !blocked && robotMode !== 0;
  }

  function motionBlockReason() {
    if (!writable) return '상단 [제어권 획득] 필요';
    if (estopLatched) return '비상정지 잠금 중 → 먼저 [비상정지 해제] 클릭';
    if (opMode === 'auto') return '자동 공정 실행 중 → 중지 후 사용 가능';
    if (!armed) return '[수동 제어 활성화] 체크 필요';
    if (busy) return '이전 로봇 명령 완료 대기 중';
    if (robotMode === 0) return '직접교시 모드 중 → [PC 원격제어] 클릭 필요';
    return '';
  }

  function renderButtons() {
    renderBadges();
    const blocked = estopLatched || opMode === 'auto';
    armChk.disabled = !writable || blocked;
    if (!writable || blocked) armed = false;
    armChk.checked = armed;

    const active = writable && armed && !busy && !blocked;
    const isSafeStopped = lastState === 3 || lastState === 5 || lastState === 9 || lastState === 10;
    const inRecovery = packmlState === 'MANUAL_RECOVERY' || lastState === 8;
    if (exitRecBtn) {
      exitRecBtn.hidden = !inRecovery;
      exitRecBtn.disabled = !(writable && inRecovery && !busy);
    }
    clearEstopBtn.disabled = !(writable && estopLatched && !busy);
    clearEstopBtn.classList.toggle('danger-pulse', writable && estopLatched);
    clearEstopBtn.title = !writable ? '상단 [제어권 획득] 후 사용 가능'
      : !estopLatched ? '현재 E-STOP 잠금 상태가 아닙니다'
      : busy ? '명령 완료 대기 중' : '클릭해 E-STOP 서버 잠금을 해제합니다';

    resetBtn.disabled = !(writable && !busy);
    resetBtn.classList.toggle('danger-pulse', writable && isSafeStopped);
    resetBtn.title = !writable ? '상단 [제어권 획득] 후 사용 가능'
      : busy ? '명령 완료 대기 중' : '제어기 안전정지(SAFE_STOP) 또는 서보꺼짐(SAFE_OFF) 리셋';

    servoOffBtn.disabled = !writable;
    servoOffBtn.title = !writable ? '상단 [제어권 획득] 후 사용 가능'
      : '2단계 하드 차단(SS1): 급정지 후 서보 전원 차단';

    const motionOk = active && robotMode !== 0;
    const mReason = motionBlockReason();
    retractBtn.disabled = !motionOk;
    homeBtn.disabled = !motionOk;
    retractBtn.title = motionOk ? 'Base +Z 50mm 수직 후퇴' : `비활성: ${mReason}`;
    homeBtn.title = motionOk ? '필요 시 수직 후퇴 후 홈 자세로 이동' : `비활성: ${mReason}`;

    const gripReason = !writable ? '상단 [제어권 획득] 필요'
      : estopLatched ? '비상정지 잠금 중 → [비상정지 해제] 필요'
      : opMode === 'auto' ? '자동 공정 실행 중'
      : !armed ? '[수동 제어 활성화] 체크 필요'
      : busy ? '명령 완료 대기 중' : '';
    openBtn.disabled = !active;
    closeBtn.disabled = !active;
    openBtn.title = active ? '그리퍼 열기 (단축키 R)' : `비활성: ${gripReason}`;
    closeBtn.title = active ? '그리퍼 닫기 (단축키 G)' : `비활성: ${gripReason}`;

    modeManualBtn.disabled = !(active && robotMode !== 0 && !moving);
    modeAutoBtn.disabled = !(active && robotMode !== 1);
    modeManualBtn.classList.toggle('danger-pulse', robotMode === 0);
    modeNow.textContent = robotMode === 0 ? '직접교시 (손 조작)' : robotMode === 1 ? 'PC 원격제어' : '확인 중';

    const dtReason = !active ? gripReason
      : robotMode === 0 ? '이미 직접교시 모드입니다'
      : moving ? '로봇이 움직이는 중 → 완전히 정지 후 전환 가능' : '';
    const pcReason = !active ? gripReason
      : robotMode === 1 ? '이미 PC 원격제어 모드입니다' : '';
    modeManualBtn.title = dtReason ? `비활성: ${dtReason}` : '손목 직접교시 버튼으로 손 조작 가능 상태로 전환';
    modeAutoBtn.title = pcReason ? `비활성: ${pcReason}` : 'PC 조그·자동 제어가 가능한 원격제어 모드로 복귀';

    speedIn.disabled = !writable;
    speedApply.disabled = !writable || speedBusy;
    speedApply.title = !writable ? '상단 [제어권 획득] 후 적용 가능' : '로봇 전체 운전 속도 비율(1~100%) 적용';

    // 블록별 잠금 사유 상시 안내 (disabled 툴팁이 안 뜨는 환경에서도 한눈에 확인)
    if (reasonRec) {
      reasonRec.textContent = mReason
        ? `후퇴·홈 잠금: ${mReason}`
        : estopLatched
          ? '원인 확인 후 [비상정지 해제]를 누르세요'
          : !safeHomeOk
            ? '홈 미복귀 상태 — 자동 공정(START_AUTO) 전 [⌂ 안전 홈 복귀]가 필요합니다'
            : '';
    }
    homeBtn.classList.toggle('danger-pulse', motionOk && !safeHomeOk);
    if (reasonMode) {
      reasonMode.textContent = dtReason && robotMode !== 0
        ? `직접교시 전환 불가: ${dtReason}`
        : (robotMode === 0 && !active ? `PC 원격 복귀 불가: ${pcReason}` : '');
    }
    if (reasonJog) {
      reasonJog.textContent = mReason ? `조그 잠금 사유: ${mReason}` : '';
    }

    if (!writable) {
      armHint.textContent = '상단 [제어권 획득] 후 사용할 수 있습니다.';
    } else if (estopLatched) {
      armHint.textContent = '비상정지(E-STOP) 잠금 상태 — 원인 확인 후 [비상정지 해제] 또는 [안전정지·서보 리셋]을 눌러주세요.';
    } else if (opMode === 'auto') {
      armHint.textContent = '자동 공정 실행 중에는 수동 제어를 사용할 수 없습니다.';
    } else if (!armed) {
      armHint.textContent = '실수 방지를 위해 [수동 제어 활성화]를 체크하면 조그(버튼·키보드)·그리퍼·홈이 열립니다.';
    } else if (busy) {
      armHint.textContent = '로봇 명령 실행 중... (완료까지 대기)';
    } else if (robotMode === 0) {
      armHint.textContent = '직접교시 모드 활성 — 손목 버튼으로 손 조작 가능 (PC 조그·홈 잠금)';
    } else {
      armHint.textContent = '수동 제어 활성 — 버튼 또는 키보드(WASD/QE/ZC · R/G 그리퍼 · Space=E-STOP)로 저속 1스텝 이동';
    }
    onRender?.({ writable, armed, busy, motionOk, estopLatched, opMode, mReason });
  }

  armChk.onchange = () => {
    armed = writable && armChk.checked;
    renderButtons();
  };

  async function callManual(endpoint, payload = {}) {
    if (!writable || busy) return false;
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
      return Boolean(r.ok && res.ok);
    } catch (e) {
      const msg = `명령 전송 오류: ${e}`;
      setStatus(msg, true);
      onNote?.(msg, true);
      return false;
    } finally {
      busy = false;
      renderButtons();
    }
  }

  clearEstopBtn.onclick = async () => {
    if (!writable || busy || !estopLatched) return;
    if (!window.confirm('주변 위험 요소를 모두 제거하셨습니까?\n서버 비상정지(E-STOP) 잠금을 해제합니다.')) return;
    busy = true;
    renderButtons();
    try {
      const r = await fetch('/api/estop/clear', { method: 'POST', headers: control.headers() });
      const res = await r.json();
      const msg = res.message || res.error || (r.ok ? '해제 완료' : '실패');
      setStatus(msg, !r.ok || !res.ok);
      onNote?.(msg, !r.ok || !res.ok);
    } catch (e) {
      setStatus(`해제 요청 오류: ${e}`, true);
    } finally {
      busy = false;
      renderButtons();
    }
  };

  servoOffBtn.onclick = async () => {
    if (!writable) return;
    if (!window.confirm('2단계 하드 차단(SS1): 급정지 후 서보 전원을 차단(STATE_SAFE_OFF)합니다.\n외부 스크립트까지 드라이버 단에서 완전히 정지됩니다. 진행할까요?')) return;
    armed = false;
    renderButtons();
    try {
      const r = await fetch('/api/manual/servo_off', { method: 'POST', headers: control.headers() });
      const res = await r.json();
      const msg = res.message || res.error || (r.ok ? '서보 차단 완료' : '실패');
      setStatus(msg, !r.ok || !res.ok);
      onNote?.(msg, !r.ok || !res.ok);
    } catch (e) {
      setStatus(`서보 차단 요청 오류: ${e}`, true);
    }
  };

  resetBtn.onclick = () => {
    if (!window.confirm('충돌·장애물 원인을 확인하고 제거하셨습니까?\n안전정지(SAFE_STOP) 또는 서보 꺼짐(SAFE_OFF) 리셋을 전송합니다.')) return;
    callManual('reset_safety');
  };

  if (exitRecBtn) {
    exitRecBtn.onclick = async () => {
      if (!writable || busy) return;
      busy = true;
      renderButtons();
      try {
        const r = await fetch('/api/transition', {
          method: 'POST',
          headers: control.headers({ 'Content-Type': 'application/json' }),
          body: JSON.stringify({ command: 'EXIT_RECOVERY' }),
        });
        const res = await r.json();
        const msg = res.message || res.error || (r.ok ? '복구 종료 (IDLE)' : '복구 종료 실패');
        setStatus(msg, !r.ok || !res.ok);
        onNote?.(msg, !r.ok || !res.ok);
      } catch (e) {
        setStatus(`전이 요청 오류: ${e}`, true);
      } finally {
        busy = false;
        renderButtons();
      }
    };
  }

  retractBtn.onclick = () => {
    const vel = Number($('manual-vel')?.value) || 30.0;
    callManual('retract_z', { dz: 50.0, vel });
  };

  homeBtn.onclick = () => {
    if (!window.confirm('필요 시 수직 안전 후퇴 후 홈 위치(0,0,90,0,90,0)로 이동합니다. 진행할까요?')) return;
    callManual('move_home', { safe_z: 120.0, vel_j: 25.0 });
  };

  modeManualBtn.onclick = () => {
    if (!window.confirm('직접교시(손 조작) 모드로 바꿉니다.\n로봇 손목의 직접교시 버튼을 누른 채 손으로 끌 수 있고, 그동안 PC 조그·홈은 막힙니다.\n주변에 사람이 다칠 위험이 없는지 확인하셨습니까?')) return;
    callManual('robot_mode', { mode: 'manual' });
  };

  modeAutoBtn.onclick = () => {
    if (!window.confirm('PC 원격제어 모드로 바꿉니다.\n직접교시 버튼에서 손을 떼고 로봇에서 떨어졌는지 확인하셨습니까?')) return;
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
    const nextLatched = Boolean(s.operation?.estop_latched);
    const nextOpMode = s.operation?.op_mode || 'manual';
    const nextPackml = s.operation?.packml_state || 'IDLE';
    const nextSafeHome = s.operation?.safe_home_ok !== false;
    const prev = [lastState, robotMode, moving, estopLatched, opMode, packmlState, safeHomeOk].join();
    lastState = s.state;
    robotMode = s.info?.mode ?? null;
    moving = Boolean(s.moving);
    estopLatched = nextLatched;
    opMode = nextOpMode;
    packmlState = nextPackml;
    safeHomeOk = nextSafeHome;
    if (prev !== [lastState, robotMode, moving, estopLatched, opMode, packmlState, safeHomeOk].join()) renderButtons();
    const pct = s.operation?.speed_pct;
    speedNow.textContent = pct == null ? '미설정' : `${pct}%`;
  }

  renderButtons();
  return { setWritable, disarm, update, isMotionReady, callManual, setStatus, headers: (...a) => control.headers(...a) };
}
