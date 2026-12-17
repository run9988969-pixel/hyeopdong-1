// 공정 관리(Process/FSM) 패널: 상태 표시 · 주문 큐 · WAITING_PICKUP 수거 확인 · 비차단 개입/복구 카드.
// v3 S4: FSM 배지/홈경고/수거카드/일시정지 게이팅은 서버 cell_state(fsm·gates.process)를 소비한다.
import { getCellState } from '/panels/status_model.js';

const $ = id => document.getElementById(id);

function el(tag, text = '', cls = '') {
  const e = document.createElement(tag);
  e.textContent = text;
  if (cls) e.className = cls;
  return e;
}

export function initProcess({ switchTab, getToken, getPin, showNote, setToken }) {
  let latestProcess = null;
  let latestSnap = null;
  let busy = false;
  let lastOrdersKey = '';
  let lastInterruptedKey = '';

  const connBadge = $('proc-conn-badge');
  const fsmBadge = $('proc-fsm-badge');
  const leftFsmBadge = $('badge-fsm');
  if (leftFsmBadge) {
    leftFsmBadge.onclick = () => switchTab?.('process');
  }
  const activeOrderEl = $('proc-active-order');
  const substepEl = $('proc-substep');
  const progressText = $('proc-progress-text');
  const progressFill = $('proc-progress-fill');
  const alertEl = $('proc-alert');
  const homeWarn = $('proc-home-warn');
  const gotoManualBtn = $('proc-goto-manual');
  const pickupCard = $('proc-pickup-card');
  const pickupOrderEl = $('proc-pickup-order');
  const confirmPickupBtn = $('proc-confirm-pickup');

  const intCard = $('proc-intervention-card');
  const intTitle = $('proc-int-title');
  const gripperLive = $('proc-gripper-live');
  const refillBox = $('proc-refill-box');
  const refillDoneBtn = $('proc-refill-done');
  const verifyBox = $('proc-verify-box');
  const verifyRetryBtn = $('proc-verify-retry');
  const verifySkipBtn = $('proc-verify-skip');
  const interruptedBox = $('proc-interrupted-box');
  const interruptedList = $('proc-interrupted-list');
  const chkGripper = $('proc-chk-gripper');
  const chkRegraspWrap = $('proc-chk-regrasp-wrap');
  const chkRegrasp = $('proc-chk-regrasp');
  const btnRetry = $('proc-btn-retry');
  const btnSkip = $('proc-btn-skip');

  const statusMsg = $('proc-status-msg');
  const queueCount = $('proc-queue-count');
  const pauseActiveBtn = $('proc-pause-active');
  const ordersTbody = $('proc-orders-tbody');
  const jsonFileIn = $('proc-json-file');
  const jsonInput = $('proc-json-input');
  const submitBtn = $('proc-submit-btn');
  const clearJsonBtn = $('proc-clear-json');

  function setStatus(msg, isErr = false) {
    if (statusMsg) {
      statusMsg.textContent = msg;
      statusMsg.className = isErr ? 'teach-status err' : 'teach-status';
    }
    showNote?.(msg, isErr);
  }

  function authHeaders() {
    const h = { 'X-Monitor': '1', 'Content-Type': 'application/json' };
    const tok = getToken?.() || '';
    const pin = getPin?.() || '';
    if (tok) h['X-Control-Token'] = tok;
    if (pin) h['X-Pin'] = pin;
    return h;
  }

  async function postJson(url, body = {}) {
    if (busy) return null;
    busy = true;
    try {
      const r = await fetch(url, {
        method: 'POST',
        headers: authHeaders(),
        body: JSON.stringify(body),
      });
      const data = await r.json().catch(() => ({}));
      if (!r.ok || data.ok === false) {
        setStatus(data.error || data.message || `요청 실패 (${r.status})`, true);
        return { ok: false, status: r.status, data };
      }
      setStatus(data.message || '완료되었습니다', false);
      return { ok: true, status: r.status, data };
    } catch (e) {
      setStatus(`통신 오류: ${e}`, true);
      return { ok: false, status: 0, data: {} };
    } finally {
      busy = false;
    }
  }

  // v3 B7: 파지 구간 일시정지 안내 — action 모드 브리지는 일반 메시지("CancelGoal 요청 전송됨")를
  // 반환하므로 클라이언트(SSE FSM 상태)가 "현재 블록 완료 후 일시정지 예정" 안내로 대체한다.
  // (backend 모드는 서버가 동일 안내 메시지를 반환 — 덮어써도 무해. 클릭 시점 상태 기준 ≤1초 stale.)
  async function requestPause() {
    const fsmState = String(latestProcess?.fsm_state || '');
    const gripPhase = fsmState === 'PICKING' || fsmState === 'REGRASPING' || fsmState === 'PLACING';
    const res = await postJson('/api/process/pause', {});
    if (res && res.ok && gripPhase) {
      setStatus('현재 블록 완료 후 일시정지 예정 (즉시 정지는 상단 E-STOP)', false);
    }
    return res;
  }

  function primaryInterruptedStep(proc) {
    const steps = Array.isArray(proc?.interrupted_steps) ? proc.interrupted_steps : [];
    return steps.length ? steps[0] : null;
  }

  function updateInterruptedButtons() {
    if (!btnRetry || !btnSkip) return;
    const step = primaryInterruptedStep(latestProcess);
    const needsRegrasp = Boolean(step && String(step.substep || '').toUpperCase() === 'REGRASPING');
    if (chkRegraspWrap) chkRegraspWrap.hidden = !needsRegrasp;
    const okGrip = Boolean(chkGripper?.checked);
    const okRegrasp = !needsRegrasp || Boolean(chkRegrasp?.checked);
    const enabled = Boolean(step) && okGrip && okRegrasp;
    btnRetry.disabled = !enabled;
    btnSkip.disabled = !enabled;
  }

  if (chkGripper) chkGripper.onchange = updateInterruptedButtons;
  if (chkRegrasp) chkRegrasp.onchange = updateInterruptedButtons;
  if (gotoManualBtn) gotoManualBtn.onclick = () => switchTab?.('manual');

  if (confirmPickupBtn) {
    confirmPickupBtn.onclick = async () => {
      const oid = latestProcess?.active_order_id || '';
      await postJson('/api/process/confirm_pickup', { order_id: oid });
    };
  }

  if (refillDoneBtn) {
    refillDoneBtn.onclick = async () => {
      const oid = latestProcess?.active_order_id || '';
      await postJson('/api/process/brick_decision', {
        order_id: oid,
        decision: 'REFILL_DONE',
      });
    };
  }

  if (verifyRetryBtn) {
    verifyRetryBtn.onclick = async () => {
      const oid = latestProcess?.active_order_id || '';
      const stepOrder = typeof latestProcess?.current_step_order === 'number' ? latestProcess.current_step_order : -1;
      await postJson('/api/process/brick_decision', {
        order_id: oid,
        decision: 'VERIFY_RETRY',
        step_order: stepOrder,
      });
    };
  }

  if (verifySkipBtn) {
    verifySkipBtn.onclick = async () => {
      const oid = latestProcess?.active_order_id || '';
      const stepOrder = typeof latestProcess?.current_step_order === 'number' ? latestProcess.current_step_order : -1;
      await postJson('/api/process/brick_decision', {
        order_id: oid,
        decision: 'VERIFY_SKIP',
        step_order: stepOrder,
      });
    };
  }

  async function sendInterruptedDecision(decision) {
    const step = primaryInterruptedStep(latestProcess);
    if (!step) return;
    const res = await postJson('/api/process/brick_decision', {
      order_id: step.order_id || latestProcess?.active_order_id || '',
      decision,
      step_order: typeof step.step_order === 'number' ? step.step_order : -1,
      gripper_cleared: Boolean(chkGripper?.checked),
      regrasp_station_cleared: Boolean(chkRegrasp?.checked),
    });
    if (res?.ok) {
      if (chkGripper) chkGripper.checked = false;
      if (chkRegrasp) chkRegrasp.checked = false;
      updateInterruptedButtons();
    }
  }

  if (btnRetry) btnRetry.onclick = () => sendInterruptedDecision('RETRY');
  if (btnSkip) btnSkip.onclick = () => sendInterruptedDecision('SKIP');

  if (pauseActiveBtn) {
    pauseActiveBtn.onclick = () => requestPause();
  }
  const pruneBtn = $('proc-prune-orders');
  if (pruneBtn) {
    pruneBtn.onclick = () => postJson('/api/process/prune', {});
  }

  if (jsonFileIn) {
    jsonFileIn.onchange = async e => {
      const file = e.target.files?.[0];
      if (!file) return;
      try {
        const txt = await file.text();
        if (jsonInput) jsonInput.value = txt;
        setStatus(`파일 로드됨: ${file.name}`, false);
      } catch (err) {
        setStatus(`파일 읽기 실패: ${err}`, true);
      } finally {
        jsonFileIn.value = '';
      }
    };
  }

  if (clearJsonBtn) {
    clearJsonBtn.onclick = () => {
      if (jsonInput) jsonInput.value = '';
    };
  }

  if (submitBtn) {
    submitBtn.onclick = async () => {
      const raw = (jsonInput?.value || '').trim();
      if (!raw) {
        setStatus('등록할 map_design JSON을 입력하거나 파일을 선택하세요.', true);
        return;
      }
      let parsed;
      try {
        parsed = JSON.parse(raw);
      } catch (e) {
        setStatus(`JSON 구문 오류: ${e.message}`, true);
        return;
      }
      const res = await postJson('/api/process/orders', { map_design: parsed });
      if (res?.ok && jsonInput) {
        jsonInput.value = '';
      }
    };
  }

  function renderOrders(proc, pg) {
    if (!ordersTbody) return;
    const orders = Array.isArray(proc?.orders) ? proc.orders : [];
    const fsmState = proc?.fsm_state || 'OFFLINE';
    const waitingPickup = fsmState === 'WAITING_PICKUP';
    const connected = Boolean(proc?.connected);
    if (queueCount) queueCount.textContent = `${orders.length}건`;

    // v3 결함수정(결함 7): dedup 키에 gates.process 포함 — canStart가 pg에 의존하므로
    // pg 변화(can_start_new/can_resume_paused)가 리렌더에 반영되도록 한다.
    const key = JSON.stringify([connected, fsmState, orders, pg?.can_start_new, pg?.can_resume_paused]);
    if (key === lastOrdersKey) return;
    lastOrdersKey = key;

    if (!orders.length) {
      ordersTbody.innerHTML = '<tr><td colspan="4" class="audit-empty">등록된 주문이 없습니다.</td></tr>';
      return;
    }

    ordersTbody.replaceChildren(...orders.map(o => {
      const tr = document.createElement('tr');
      const oid = String(o.order_id || o.id || '');
      const status = String(o.status || '').toUpperCase();
      const comp = Number(o.completed_blocks ?? o.completed_count ?? o.placed_count ?? 0);
      const tot = Number(o.total_blocks ?? o.total_steps ?? 0);

      const tdId = document.createElement('td');
      tdId.append(el('code', oid));
      const tdSt = document.createElement('td');
      tdSt.append(el('span', status || '–', `proc-st-pill ${status.toLowerCase()}`));
      const tdProg = el('td', `${comp} / ${tot}`);
      const tdAct = document.createElement('td');
      tdAct.className = 'proc-row-actions';

      // v3 결함수정(결함 7): canStart를 서버 gates.process로 게이팅 — 구 로직(connected &&
      // !waitingPickup && status)은 다른 주문 실행 중(PICKING/PLACING)·ABORTED에도 시작 버튼을
      // 활성화했다. QUEUED(신규)→can_start_new, PAUSED(이어하기)→can_resume_paused.
      // 게이트는 자문(advisory) — 서버 preflight 권위 불변, UI 일관성 목적.
      const canStart = connected && !waitingPickup && (
        (status === 'QUEUED' && Boolean(pg?.can_start_new)) ||
        (status === 'PAUSED' && Boolean(pg?.can_resume_paused))
      );
      const startBtn = el('button', status === 'PAUSED' ? '▶ 이어하기' : '▶ 시작', 'proc-act-btn primary');
      startBtn.type = 'button';
      startBtn.disabled = !canStart;
      startBtn.onclick = async () => {
        const res = await postJson('/api/process/start', { order_id: oid });
        // v3 S2 TOCTOU: 시작 실패 후 서버가 lease를 복구한 경우(lease_restored=true)
        // controlPanel.setToken으로 토큰·소유자·역할·lastSeq·sessionStorage·EventSource를 원자적 복원.
        if (res && res.data && res.data.lease_restored) {
          setToken?.(res.data);
        }
      };

      const pauseBtn = el('button', '⏸ 일시정지', 'proc-act-btn');
      pauseBtn.type = 'button';
      pauseBtn.disabled = !(connected && status === 'RUNNING');
      pauseBtn.onclick = () => requestPause();

      const cancelBtn = el('button', '✕ 취소', 'proc-act-btn');
      cancelBtn.type = 'button';
      cancelBtn.disabled = !(connected && status !== 'COMPLETED' && status !== 'DONE' && status !== 'CANCELLED');
      cancelBtn.onclick = () => postJson('/api/process/cancel', { order_id: oid, reason: 'hmi_cancel' });

      const delBtn = el('button', '🗑 삭제', 'proc-act-btn');
      delBtn.type = 'button';
      delBtn.disabled = !(connected && status !== 'RUNNING');
      delBtn.onclick = () => postJson('/api/process/delete', { order_id: oid });

      tdAct.append(startBtn, pauseBtn, cancelBtn, delBtn);
      tr.append(tdId, tdSt, tdProg, tdAct);
      return tr;
    }));
  }

  function renderInterrupted(proc, snap) {
    const steps = Array.isArray(proc?.interrupted_steps) ? proc.interrupted_steps : [];
    const unresolved = Number(proc?.unresolved_count || steps.length || 0);
    const fsmState = proc?.fsm_state || 'OFFLINE';

    const showRefill = fsmState === 'PAUSED_REFILL';
    const showVerify = fsmState === 'PAUSED_VERIFY';
    const showInterrupted = unresolved > 0 || fsmState === 'ABORTED';
    const showAny = Boolean(proc?.connected) && (showRefill || showVerify || showInterrupted);

    if (intCard) intCard.hidden = !showAny;
    if (refillBox) refillBox.hidden = !showRefill;
    if (verifyBox) verifyBox.hidden = !showVerify;
    if (interruptedBox) interruptedBox.hidden = !showInterrupted;

    if (intTitle) {
      intTitle.textContent = showRefill
        ? '공급대 블록 보충 필요 (PAUSED_REFILL)'
        : showVerify
          ? '블록 끼움 검증 실패 (PAUSED_VERIFY)'
          : `중단 블록 복구 필요 (${unresolved}건)`;
    }

    if (gripperLive && snap) {
      const gRad = snap.gripper_rad;
      const gTxt = !snap.gripper_fresh || gRad == null
        ? '센서 미수신'
        : `${Number(gRad).toFixed(3)} rad (${gRad < 0.25 ? '열림' : '닫힘/파지'})`;
      gripperLive.textContent = `그리퍼: ${gTxt}`;
    }

    const iKey = JSON.stringify(steps);
    if (interruptedList && iKey !== lastInterruptedKey) {
      lastInterruptedKey = iKey;
      if (!steps.length) {
        interruptedList.replaceChildren(el('div', '중단 단계 상세 없음', 'audit-empty'));
      } else {
        interruptedList.replaceChildren(...steps.map(st => {
          const item = el('div', '', 'proc-int-item');
          item.textContent = `주문 ${st.order_id || '–'} · #${st.step_order ?? '–'} · 블록 ${st.block_id || '–'} · 단계 ${st.substep || '–'}`;
          return item;
        }));
      }
      updateInterruptedButtons();
    }
  }

  function update(s) {
    latestSnap = s;
    const proc = s?.process || {
      connected: false,
      fsm_state: 'OFFLINE',
      active_order_id: '',
      current_step_order: -1,
      completed_blocks: 0,
      total_blocks: 0,
      active_block_id: '',
      substep: '',
      unresolved_count: 0,
      interrupted_steps: [],
      orders: [],
      alert: '',
    };
    latestProcess = proc;

    // v3 S4: 서버 cell_state 소비 — fsm 배지/홈경고/수거카드 + gates.process 일시정지 게이팅.
    const cs = getCellState(s);
    const fsm = cs.fsm;
    const pg = cs.gates.process;

    const fsmState = String(proc.fsm_state || 'OFFLINE');
    const connected = Boolean(proc.connected);
    if (connBadge) {
      connBadge.textContent = connected ? `FSM 연결됨 (v${proc.station_version || 0})` : 'FSM 오프라인';
      connBadge.style.color = connected ? 'var(--ok)' : 'var(--dim)';
    }
    if (fsmBadge) {
      fsmBadge.textContent = fsmState;
      // v3 S4: 서버 fsm.badge_class 소비 (offline/stop/running/warn/pickup/idle 통일 기준)
      fsmBadge.className = `proc-badge ${fsm.badge_class}`;
    }
    if (leftFsmBadge) {
      const lv = !connected ? 'dim'
        : fsmState === 'ABORTED' ? 'stop'
        : (fsmState === 'PAUSED_REFILL' || fsmState === 'PAUSED_VERIFY' || fsmState === 'WAITING_PICKUP') ? 'warn'
        : fsmState === 'IDLE' ? 'ok' : 'info';
      leftFsmBadge.className = `sbadge ${lv}`;
      const b = leftFsmBadge.querySelector('b');
      if (b) b.textContent = connected ? fsmState : 'OFFLINE';
    }
    const headFsm = $('head-fsm');
    if (headFsm) {
      headFsm.textContent = connected ? fsmState : 'OFFLINE';
      headFsm.style.color = !connected ? 'var(--dim)'
        : fsmState === 'ABORTED' ? 'var(--stop)'
        : (fsmState === 'PAUSED_REFILL' || fsmState === 'PAUSED_VERIFY' || fsmState === 'WAITING_PICKUP') ? 'var(--warn)'
        : fsmState === 'IDLE' ? 'var(--ok)' : 'var(--info)';
    }
    if (activeOrderEl) activeOrderEl.textContent = proc.active_order_id || '–';
    if (substepEl) substepEl.textContent = proc.substep || '–';

    const comp = Number(proc.completed_blocks || 0);
    const tot = Number(proc.total_blocks || 0);
    const pct = tot > 0 ? Math.min(100, Math.round((comp / tot) * 100)) : 0;
    if (progressText) progressText.textContent = `${comp} / ${tot} (${pct}%)`;
    if (progressFill) progressFill.style.width = `${pct}%`;

    if (alertEl) {
      const msg = String(proc.alert || '').trim();
      alertEl.hidden = !msg;
      alertEl.textContent = msg;
    }

    // safe_home_ok === false while IDLE — v3 S4: 서버 fsm.show_home_warn 소비
    if (homeWarn) {
      homeWarn.hidden = !fsm.show_home_warn;
    }

    // WAITING_PICKUP card — v3 S4: 서버 fsm.show_pickup_card 소비
    if (pickupCard) {
      pickupCard.hidden = !fsm.show_pickup_card;
      if (pickupOrderEl) pickupOrderEl.textContent = proc.active_order_id ? `주문: ${proc.active_order_id}` : '';
    }

    // v3 S4: gates.process.can_pause 소비 (ACTIVE_FSM 통일 기준 — 구 fsmState==='RUNNING' 단독 확장)
    if (pauseActiveBtn) {
      pauseActiveBtn.disabled = !pg.can_pause;
    }

    renderInterrupted(proc, s);
    renderOrders(proc, pg);
  }

  return { update };
}
