// 수동 제어·안전 복구 서브모듈: 상황별 복구 스텝퍼, E-STOP/리셋/SS1, 모드/속도, 후퇴/홈, 그리퍼.
import { getCellState } from '/panels/status_model.js';
import { confirmDialog } from '/panels/confirm.js';

const $ = id => document.getElementById(id);

export function initSafety(control, { onNote, onRender }) {
  let writable = false;
  let armed = false;
  let busy = false;
  let connected = false;
  let demo = false;
  let lastState = null;
  let robotMode = null;   // 0=직접교시(손 조작), 1=PC 원격제어
  let moving = false;
  let speedBusy = false;
  let estopLatched = false;
  let estopReason = '';
  let driverUnresponsive = false;
  let opMode = 'manual';
  let packmlState = 'IDLE';
  let safeHomeOk = true;
  let lastStepsKey = '';
  let latestSnap = null;   // 최근 SSE 스냅샷 — getCellState(latestSnap)로 cell_state 소비 (renderButtons는 이벤트에서도 호출됨)

  const armChk = $('manual-arm');
  const armHint = $('manual-arm-hint');
  const statusEl = $('manual-status');
  const heroBox = $('hero-status');
  const heroIcon = $('hero-icon');
  const heroTitle = $('hero-title');
  const heroSub = $('hero-sub');
  const recCard = $('recovery-card');
  const recHeading = $('recovery-heading');
  const recCtrlHint = $('recovery-ctrl-hint');
  const recStepsEl = $('recovery-steps');
  const recHazardWrap = $('recovery-hazard-wrap');
  const recHazardChk = $('recovery-hazard-chk');
  const recFeedback = $('recovery-feedback');
  let hazardAck = false;
  if (recHazardChk) {
    recHazardChk.addEventListener('change', () => {
      hazardAck = Boolean(recHazardChk.checked);
      renderButtons();
    });
  }
  const recGripOpenBtn = $('manual-rec-grip-open');
  const clearEstopBtn = $('manual-clear-estop');
  const resetBtn = $('manual-reset-safety');
  const servoOffBtn = $('manual-servo-off');
  const retractBtn = $('manual-retract');
  const homeBtn = $('manual-home');
  const homeVelSel = $('manual-home-vel');
  const exitRecBtn = $('manual-exit-recovery');
  const enterManualBtn = $('manual-enter-manual');
  const stopAutoBtn = $('manual-stop-auto');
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
    // v3 결함수정(결함 7): 옛 로컬 식(estopLatched) 대신 서버 권위 인터락 mm.allowed를 사용.
    // renderButtons의 active/motionOk 기준과 통일 — 키보드·버튼 조그 가드를 서버 인터락과 동기화.
    // (mm.allowed는 stopped_or_latched·dsr_not_ready까지 커버해 estopLatched보다 권위적)
    const cs = getCellState(latestSnap);
    const mm = cs.gates.manual_motion;
    const blocked = !mm.allowed || opMode === 'auto';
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

  // v3 S4: cell_state(status/recovery) 소비 — 구 deriveStatusModel 평면 출력 대체.
  // recovery 버튼: grip_open/clear_estop/reset/exit_recovery + 신규 HELD 탈출 enter_manual/stop_auto.
  function renderRecoveryCard(cs) {
    const csStatus = cs.status;
    if (heroBox) {
      heroBox.className = `hero-status ${csStatus.level}`;
      if (heroIcon) heroIcon.textContent = csStatus.icon;
      if (heroTitle) heroTitle.textContent = csStatus.title;
      if (heroSub) heroSub.textContent = csStatus.subtitle;
    }
    if (!recCard) return;
    const rec = cs.recovery;
    if (!rec) {
      recCard.hidden = true;
      hazardAck = false;
      if (recHazardChk) recHazardChk.checked = false;
      if (recHazardWrap) recHazardWrap.hidden = true;
      if (recGripOpenBtn) recGripOpenBtn.hidden = true;
      clearEstopBtn.hidden = true;
      resetBtn.hidden = true;
      if (exitRecBtn) exitRecBtn.hidden = true;
      if (enterManualBtn) enterManualBtn.hidden = true;
      if (stopAutoBtn) stopAutoBtn.hidden = true;
      return;
    }
    const needHazardAck = Boolean(rec.need_hazard_ack);
    if (!needHazardAck) {
      hazardAck = false;
      if (recHazardChk) recHazardChk.checked = false;
    }
    if (recHazardWrap) recHazardWrap.hidden = !needHazardAck;
    recCard.hidden = false;
    recCard.className = `recovery-card${csStatus.level === 'stop' ? ' stop' : ''}`;
    if (recHeading) recHeading.textContent = rec.heading;
    const recButtons = rec.buttons || [];
    if (recCtrlHint) {
      // 구 needControlNote 대체: 제어권 없이 쓸 수 버튼이 있을 때만 안내 (v3 — writable는 브라우저 로컬)
      recCtrlHint.textContent = (!writable && recButtons.length > 0) ? '먼저 상단 [제어권 획득] 필요' : '';
    }
    const displaySteps = needHazardAck && hazardAck
      ? rec.steps.map((st, idx) => (idx === 0 ? { ...st, state: 'done' } : idx === 1 ? { ...st, state: 'now' } : st))
      : rec.steps;
    const stepsKey = JSON.stringify(displaySteps);
    if (recStepsEl && stepsKey !== lastStepsKey) {
      lastStepsKey = stepsKey;
      recStepsEl.replaceChildren(...displaySteps.map((st, idx) => {
        const li = document.createElement('li');
        li.className = st.state;
        const badge = document.createElement('span');
        badge.className = 'step-num';
        badge.textContent = st.state === 'done' ? '✓' : String(idx + 1);
        const span = document.createElement('span');
        span.textContent = st.text;
        li.append(badge, span);
        return li;
      }));
    }

    const showSet = new Set(recButtons);
    const showGripOpen = showSet.has('grip_open');
    const showClear = showSet.has('clear_estop');
    const showReset = showSet.has('reset');
    const showExit = showSet.has('exit_recovery');
    const showEnterManual = showSet.has('enter_manual');
    const showStopAuto = showSet.has('stop_auto');

    if (recGripOpenBtn) {
      recGripOpenBtn.hidden = !showGripOpen;
      recGripOpenBtn.disabled = !(writable && showGripOpen && !busy && opMode !== 'auto');
      recGripOpenBtn.title = !writable ? '상단 [제어권 획득] 후 사용 가능'
        : busy ? '명령 완료 대기 중' : '정지 상태에서도 그리퍼(DO)를 열어 블록 끼임·장력을 해제합니다';
    }
    clearEstopBtn.hidden = !showClear;
    resetBtn.hidden = !showReset;
    if (exitRecBtn) exitRecBtn.hidden = !showExit;
    if (enterManualBtn) enterManualBtn.hidden = !showEnterManual;
    if (stopAutoBtn) stopAutoBtn.hidden = !showStopAuto;

    const isHwEstop = lastState === 6;
    clearEstopBtn.disabled = !(writable && showClear && estopLatched && !busy);
    clearEstopBtn.classList.toggle('danger-pulse', rec.primary_btn === 'clear_estop' && !clearEstopBtn.disabled);
    clearEstopBtn.title = !writable ? '상단 [제어권 획득] 후 사용 가능'
      : busy ? '명령 완료 대기 중' : '클릭해 E-STOP 서버 잠금을 해제합니다';

    resetBtn.disabled = !(writable && showReset && !busy && !isHwEstop && (!needHazardAck || hazardAck));
    resetBtn.classList.toggle('danger-pulse', rec.primary_btn === 'reset' && !resetBtn.disabled);
    resetBtn.title = isHwEstop ? '물리 E-STOP 버튼(제어박스·TP)을 먼저 돌려 해제하세요'
      : (needHazardAck && !hazardAck) ? '먼저 위 [1단계 완료 확인] 체크박스를 선택하세요'
      : !writable ? '상단 [제어권 획득] 후 사용 가능'
      : busy ? '명령 완료 대기 중' : '제어기 안전정지(SAFE_STOP/2) 또는 서보꺼짐(SAFE_OFF/2) 리셋';

    if (exitRecBtn) {
      exitRecBtn.disabled = !(writable && showExit && !busy);
      exitRecBtn.classList.toggle('primary', rec.primary_btn === 'exit_recovery' && !exitRecBtn.disabled);
      exitRecBtn.title = !writable ? '상단 [제어권 획득] 후 사용 가능'
        : busy ? '명령 완료 대기 중' : '복구를 마치고 정상 대기(IDLE) 상태로 전환합니다';
    }
    // HELD 탈출 버튼 (v3 B6-4): 수동 복구 전환(ENTER_MANUAL) / 자동 공정 종료(STOP_AUTO)
    if (enterManualBtn) {
      enterManualBtn.disabled = !(writable && showEnterManual && !busy);
      enterManualBtn.classList.toggle('primary', rec.primary_btn === 'enter_manual' && !enterManualBtn.disabled);
      enterManualBtn.title = !writable ? '상단 [제어권 획득] 후 사용 가능'
        : busy ? '명령 완료 대기 중' : '일시정지(HELD) 공정을 수동 복구(MANUAL_RECOVERY)로 전환합니다';
    }
    if (stopAutoBtn) {
      stopAutoBtn.disabled = !(writable && showStopAuto && !busy);
      stopAutoBtn.classList.toggle('primary', rec.primary_btn === 'stop_auto' && !stopAutoBtn.disabled);
      stopAutoBtn.title = !writable ? '상단 [제어권 획득] 후 사용 가능'
        : busy ? '명령 완료 대기 중' : '일시정지(HELD) 자동 공정을 종료(IDLE)합니다';
    }
  }

  function setRecoveryFeedback(msg = '', level = 'info') {
    if (!recFeedback) return;
    if (!msg) {
      recFeedback.hidden = true;
      recFeedback.textContent = '';
      recFeedback.className = 'recovery-feedback';
      return;
    }
    recFeedback.hidden = false;
    recFeedback.textContent = msg;
    recFeedback.className = `recovery-feedback${level === 'err' ? ' err' : level === 'ok' ? ' ok' : ''}`;
  }

  function renderButtons() {
    renderBadges();
    // v3 S4: 단일 해석기 출력 소비 — cell_state.status/recovery + gates.manual_motion(서버 권위 인터락).
    const cs = getCellState(latestSnap);
    const mm = cs.gates.manual_motion;
    renderRecoveryCard(cs);
    if (!cs.recovery) setRecoveryFeedback('');

    // 로컬 UI 상태(gates가 모름): 제어권·arm 체크·명령 진행·모드·이동. 시스템 차단 판정은 mm이 권위.
    const armAllowed = writable && mm.allow_arm;
    armChk.disabled = !armAllowed;
    if (!armAllowed) armed = false;
    armChk.checked = armed;

    const active = writable && armed && !busy && mm.allowed && opMode !== 'auto';

    servoOffBtn.disabled = !writable;
    servoOffBtn.title = !writable ? '상단 [제어권 획득] 후 사용 가능'
      : '2단계 하드 차단(SS1): 급정지 후 서보 전원 차단';

    const motionOk = active && robotMode !== 0;
    const isSafeStopped = lastState === 3 || lastState === 5 || lastState === 6 || lastState === 9 || lastState === 10;
    // 시스템 차단 사유는 mm.reason(서버)이 권위, 그 외(제어권/arm/busy/모드)는 로컬 사유
    const mReason = !mm.allowed
      ? (mm.reason || '수동 이동이 차단된 상태입니다')
      : motionBlockReason();
    const inDsrRecovery = lastState === 8;
    retractBtn.disabled = !motionOk;
    homeBtn.disabled = !motionOk || !mm.allow_home;
    if (homeVelSel) homeVelSel.disabled = !motionOk || !mm.allow_home;
    retractBtn.title = motionOk ? 'Base +Z 50mm 수직 후퇴' : `비활성: ${mReason}`;
    homeBtn.title = inDsrRecovery
      ? 'RECOVERY(8) 상태에서는 조그·수직 후퇴로 한계 영역 탈출 후 [✓ 복구 종료]를 먼저 실행하세요'
      : motionOk ? '필요 시 수직 후퇴 후 홈 자세로 이동' : `비활성: ${mReason}`;

    const gripReason = !writable ? '상단 [제어권 획득] 필요'
      : isSafeStopped ? '제어기 안전정지 중 → [안전정지·서보 리셋] 필요'
      : estopLatched ? '비상정지 잠금 중 → [비상정지 해제] 필요'
      : opMode === 'auto' ? '자동 공정 실행 중'
      : !armed ? '[수동 제어 활성화] 체크 필요'
      : busy ? '명령 완료 대기 중' : '';
    const canGripOpen = writable && !busy && opMode !== 'auto' && (armed || mm.allow_grip_open_override);
    openBtn.disabled = !canGripOpen;
    closeBtn.disabled = !active;
    openBtn.title = canGripOpen
      ? (isSafeStopped || estopLatched ? '정지 상태 예외 허용: 그리퍼 열기 (끼임 해소)' : '그리퍼 열기 (단축키 R)')
      : `비활성: ${gripReason}`;
    closeBtn.title = active ? '그리퍼 닫기 (단축키 G)' : `비활성: ${gripReason}`;

    modeManualBtn.disabled = !(active && robotMode !== 0 && !moving && mm.allow_direct_teach);
    modeAutoBtn.disabled = !(active && robotMode !== 1 && mm.allow_pc_mode);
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
        : inDsrRecovery
          ? 'RECOVERY(8): 수직 후퇴·조그로 탈출 후 위 [✓ 복구 종료] 클릭'
          : !safeHomeOk
            ? '홈 미복귀 상태 — 자동 공정 전 [⌂ 안전 홈 복귀] 필요'
            : '';
    }
    homeBtn.classList.toggle('danger-pulse', motionOk && !inDsrRecovery && !safeHomeOk);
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
    } else if (isSafeStopped) {
      armHint.textContent = '제어기 안전정지 상태 — 위 복구 가이드의 [안전정지·서보 리셋]을 먼저 실행하세요.';
    } else if (estopLatched) {
      armHint.textContent = '비상정지(E-STOP) 잠금 상태 — 원인 확인 후 위 [비상정지 해제]를 눌러주세요.';
    } else if (opMode === 'auto') {
      armHint.textContent = '자동 공정 실행 중에는 수동 제어를 사용할 수 없습니다.';
    } else if (!armed) {
      armHint.textContent = '실수 방지를 위해 [수동 제어 활성화]를 체크하면 조그(버튼·키보드)·그리퍼·홈이 열립니다.';
    } else if (busy) {
      armHint.textContent = '로봇 명령 실행 중... (완료까지 대기)';
    } else if (robotMode === 0) {
      armHint.textContent = '직접교시 모드 활성 — 손목 버튼으로 손 조작 가능 (PC 조그·홈 잠금)';
    } else {
      armHint.textContent = '수동 제어 활성 — 버튼 또는 키보드(WASD/QE/ZC · R/G 그리퍼 · Space=E-STOP)로 이동 가능';
    }
    const teachJogEl = $('teach-jog-status');
    const teachStrip = $('teach-jog-strip');
    if (teachJogEl) {
      teachJogEl.textContent = motionOk
        ? '⌨ 키보드 조그 활성 — 이 탭에서도 WASD/QE/ZC(이동) · R/G(그리퍼) · Space(E-STOP)로 바로 움직이며 캡처할 수 있습니다.'
        : `⌨ 키보드 조그 대기 (${mReason || '비활성'}) — 수동 제어 탭에서 [수동 제어 활성화] 후 사용하세요.`;
    }
    if (teachStrip) teachStrip.classList.toggle('on', motionOk);
    onRender?.({ writable, armed, busy, motionOk, estopLatched, opMode, mReason });
  }

  armChk.onchange = () => {
    armed = writable && armChk.checked;
    armChk.blur();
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
    if (!(await confirmDialog(
      '주변 위험 요소를 모두 제거하셨습니까?\n서버 비상정지(E-STOP) 잠금을 해제합니다.',
      { title: '비상정지 해제', okLabel: '해제 실행', danger: true },
    ))) return;
    busy = true;
    setRecoveryFeedback('⏳ 비상정지 잠금 해제 요청 중...', 'info');
    renderButtons();
    try {
      const r = await fetch('/api/estop/clear', { method: 'POST', headers: control.headers() });
      const res = await r.json();
      const ok = Boolean(r.ok && res.ok);
      const msg = res.message || res.error || (ok ? '해제 완료' : '실패');
      setStatus(msg, !ok);
      setRecoveryFeedback((ok ? '✓ ' : '✕ ') + msg, ok ? 'ok' : 'err');
      onNote?.(msg, !ok);
    } catch (e) {
      const msg = `해제 요청 오류: ${e}`;
      setStatus(msg, true);
      setRecoveryFeedback('✕ ' + msg, 'err');
    } finally {
      busy = false;
      renderButtons();
    }
  };

  servoOffBtn.onclick = async () => {
    if (!writable) return;
    if (!(await confirmDialog(
      '2단계 하드 차단(SS1): 급정지 후 서보 전원을 차단(STATE_SAFE_OFF)합니다.\n외부 스크립트까지 드라이버 단에서 완전히 정지됩니다. 진행할까요?',
      { title: '서보 전원 차단 (SS1)', okLabel: '서보 차단', danger: true },
    ))) return;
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

  resetBtn.onclick = async () => {
    if (!writable || busy) return;
    if (!(await confirmDialog(
      '충돌·장애물 원인을 확인하고 제거하셨습니까?\n안전정지(SAFE_STOP) 또는 서보 꺼짐(SAFE_OFF) 리셋을 전송합니다.',
      { title: '안전정지 · 서보 리셋', okLabel: '리셋 전송', danger: true },
    ))) return;
    setRecoveryFeedback('⏳ 제어기에 안전정지·서보 리셋 전송 중... (최대 5~10초 응답 대기)', 'info');
    const ok = await callManual('reset_safety');
    const msg = statusEl.textContent || (ok ? '리셋 완료' : '리셋 실패');
    setRecoveryFeedback((ok ? '✓ ' : '✕ ') + msg, ok ? 'ok' : 'err');
  };

  if (exitRecBtn) {
    exitRecBtn.onclick = async () => {
      if (!writable || busy) return;
      busy = true;
      setRecoveryFeedback('⏳ 복구 종료 (IDLE) 전환 요청 중...', 'info');
      renderButtons();
      try {
        const r = await fetch('/api/transition', {
          method: 'POST',
          headers: control.headers({ 'Content-Type': 'application/json' }),
          body: JSON.stringify({ command: 'EXIT_RECOVERY' }),
        });
        const res = await r.json();
        const ok = Boolean(r.ok && res.ok);
        const msg = res.message || res.error || (ok ? '복구 종료 (IDLE)' : '복구 종료 실패');
        setStatus(msg, !ok);
        setRecoveryFeedback((ok ? '✓ ' : '✕ ') + msg, ok ? 'ok' : 'err');
        onNote?.(msg, !ok);
      } catch (e) {
        const msg = `전이 요청 오류: ${e}`;
        setStatus(msg, true);
        setRecoveryFeedback('✕ ' + msg, 'err');
      } finally {
        busy = false;
        renderButtons();
      }
    };
  }

  // HELD 탈출 버튼 (v3 B6-4): 수동 복구 전환(ENTER_MANUAL) / 자동 공정 종료(STOP_AUTO)
  async function sendTransition(command, loadingMsg, okMsg, failMsg) {
    if (!writable || busy) return;
    busy = true;
    setRecoveryFeedback(`⏳ ${loadingMsg}`, 'info');
    renderButtons();
    try {
      const r = await fetch('/api/transition', {
        method: 'POST',
        headers: control.headers({ 'Content-Type': 'application/json' }),
        body: JSON.stringify({ command }),
      });
      const res = await r.json();
      const ok = Boolean(r.ok && res.ok);
      const msg = res.message || res.error || (ok ? okMsg : failMsg);
      setStatus(msg, !ok);
      setRecoveryFeedback((ok ? '✓ ' : '✕ ') + msg, ok ? 'ok' : 'err');
      onNote?.(msg, !ok);
    } catch (e) {
      const msg = `전이 요청 오류: ${e}`;
      setStatus(msg, true);
      setRecoveryFeedback('✕ ' + msg, 'err');
    } finally {
      busy = false;
      renderButtons();
    }
  }

  if (enterManualBtn) {
    enterManualBtn.onclick = () => sendTransition(
      'ENTER_MANUAL', '수동 복구 전환 요청 중...', '수동 복구 전환 (MANUAL_RECOVERY)', '수동 복구 전환 실패');
  }
  if (stopAutoBtn) {
    stopAutoBtn.onclick = () => sendTransition(
      'STOP_AUTO', '자동 공정 종료 요청 중...', '자동 공정 종료 (IDLE)', '자동 공정 종료 실패');
  }

  retractBtn.onclick = () => {
    const vel = Number($('manual-vel')?.value) || 30.0;
    callManual('retract_z', { dz: 50.0, vel });
  };

  if (homeVelSel) {
    homeVelSel.onchange = () => homeVelSel.blur();
  }

  homeBtn.onclick = async () => {
    const vj = Number(homeVelSel?.value) || 12.0;
    if (!(await confirmDialog(
      `필요 시 수직 안전 후퇴 후 홈 위치(0,0,90,0,90,0)로 이동합니다 (속도 ${vj}°/s). 진행할까요?`,
      { title: '안전 홈 복귀', okLabel: '홈 이동' },
    ))) return;
    callManual('move_home', { safe_z: 120.0, vel_j: vj });
  };

  modeManualBtn.onclick = async () => {
    if (!(await confirmDialog(
      '직접교시(손 조작) 모드로 바꿉니다.\n로봇 손목의 직접교시 버튼을 누른 채 손으로 끌 수 있고, 그동안 PC 조그·홈은 막힙니다.\n주변에 사람이 다칠 위험이 없는지 확인하셨습니까?',
      { title: '직접교시 모드 전환', okLabel: '전환' },
    ))) return;
    callManual('robot_mode', { mode: 'manual' });
  };

  modeAutoBtn.onclick = async () => {
    if (!(await confirmDialog(
      'PC 원격제어 모드로 바꿉니다.\n직접교시 버튼에서 손을 떼고 로봇에서 떨어졌는지 확인하셨습니까?',
      { title: 'PC 원격제어 모드 전환', okLabel: '전환' },
    ))) return;
    callManual('robot_mode', { mode: 'auto' });
  };

  speedIn.oninput = () => { speedVal.textContent = `${speedIn.value}%`; };
  speedIn.onchange = () => { speedIn.blur(); };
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
  if (recGripOpenBtn) {
    recGripOpenBtn.onclick = () => callManual('gripper', { action: 'open' });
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
    latestSnap = s;   // getCellState(latestSnap) 소비용 — 이벤트 기반 renderButtons()도 최근 스냅샷 사용
    const nextConnected = Boolean(s.connected);
    const nextDemo = Boolean(s.demo);
    const nextLatched = Boolean(s.operation?.estop_latched);
    const nextReason = String(s.operation?.estop_reason || '');
    const nextUnresp = Boolean(s.operation?.driver_unresponsive);
    const nextOpMode = s.operation?.op_mode || 'manual';
    const nextPackml = s.operation?.packml_state || 'IDLE';
    const nextSafeHome = s.operation?.safe_home_ok !== false;
    const prev = [connected, demo, lastState, robotMode, moving, estopLatched, estopReason, driverUnresponsive, opMode, packmlState, safeHomeOk].join('|');
    connected = nextConnected;
    demo = nextDemo;
    const opDsr = s.operation && s.operation.dsr_state !== undefined ? s.operation.dsr_state : undefined;
    lastState = opDsr !== undefined ? opDsr : s.state;
    robotMode = s.info?.mode ?? null;
    moving = Boolean(s.moving);
    estopLatched = nextLatched;
    estopReason = nextReason;
    driverUnresponsive = nextUnresp;
    opMode = nextOpMode;
    packmlState = nextPackml;
    safeHomeOk = nextSafeHome;
    const curr = [connected, demo, lastState, robotMode, moving, estopLatched, estopReason, driverUnresponsive, opMode, packmlState, safeHomeOk].join('|');
    if (prev !== curr) renderButtons();
    const pct = s.operation?.speed_pct;
    speedNow.textContent = pct == null ? '미설정' : `${pct}%`;
  }

  renderButtons();
  return { setWritable, disarm, update, isMotionReady, callManual, setStatus, headers: (...a) => control.headers(...a) };
}
