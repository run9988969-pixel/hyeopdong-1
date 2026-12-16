// 공정 관리(Process/FSM) 패널: 상태 표시 · 주문 큐 · WAITING_PICKUP 수거 확인 · 비차단 개입/복구 카드.
const $ = id => document.getElementById(id);

function el(tag, text = '', cls = '') {
  const e = document.createElement(tag);
  e.textContent = text;
  if (cls) e.className = cls;
  return e;
}

const FSM_BADGE_CLASS = {
  IDLE: 'idle',
  RUNNING: 'running',
  PAUSED: 'warn',
  PAUSED_REFILL: 'warn',
  PAUSED_VERIFY: 'warn',
  WAITING_PICKUP: 'pickup',
  ABORTED: 'stop',
  OFFLINE: 'offline',
};

export function initProcess({ switchTab, getToken, getPin, showNote }) {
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
  const discardToggle = $('proc-discard-toggle');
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
    pauseActiveBtn.onclick = () => postJson('/api/process/pause', {});
  }

  // 끼움 실패 시 버리고 재시도 on/off (block_fsm_node discard_retries 파라미터)
  if (discardToggle) {
    discardToggle.onclick = async () => {
      const cur = latestProcess?.discard_retries;
      if (cur === null || cur === undefined) return;
      const res = await postJson('/api/process/discard', { enabled: !(Number(cur) > 0) });
      if (res?.ok && latestProcess) {
        latestProcess.discard_retries = res.data.discard_retries;
        renderDiscard(latestProcess);
      }
    };
  }

  function renderDiscard(proc) {
    if (!discardToggle) return;
    const v = proc?.discard_retries;
    const known = Boolean(proc?.connected) && v !== null && v !== undefined;
    discardToggle.disabled = !known;
    if (!known) {
      discardToggle.textContent = '–';
      discardToggle.className = 'proc-toggle off';
      return;
    }
    const on = Number(v) > 0;
    discardToggle.textContent = on ? (Number(v) > 1 ? `켜짐 (${v}회)` : '켜짐') : '꺼짐';
    discardToggle.className = `proc-toggle ${on ? 'on' : 'off'}`;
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

  function renderOrders(proc) {
    if (!ordersTbody) return;
    const orders = Array.isArray(proc?.orders) ? proc.orders : [];
    const fsmState = proc?.fsm_state || 'OFFLINE';
    const waitingPickup = fsmState === 'WAITING_PICKUP';
    const connected = Boolean(proc?.connected);
    if (queueCount) queueCount.textContent = `${orders.length}건`;

    const key = JSON.stringify([connected, fsmState, orders]);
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
      const comp = Number(o.completed_blocks ?? o.placed_count ?? 0);
      const tot = Number(o.total_blocks ?? 0);

      const tdId = document.createElement('td');
      tdId.append(el('code', oid));
      const tdSt = document.createElement('td');
      tdSt.append(el('span', status || '–', `proc-st-pill ${status.toLowerCase()}`));
      const tdProg = el('td', `${comp} / ${tot}`);
      const tdAct = document.createElement('td');
      tdAct.className = 'proc-row-actions';

      const canStart = connected && !waitingPickup && (status === 'QUEUED' || status === 'PAUSED');
      const startBtn = el('button', status === 'PAUSED' ? '▶ 이어하기' : '▶ 시작', 'proc-act-btn primary');
      startBtn.type = 'button';
      startBtn.disabled = !canStart;
      startBtn.onclick = () => postJson('/api/process/start', { order_id: oid });

      const pauseBtn = el('button', '⏸ 일시정지', 'proc-act-btn');
      pauseBtn.type = 'button';
      pauseBtn.disabled = !(connected && status === 'RUNNING');
      pauseBtn.onclick = () => postJson('/api/process/pause', {});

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

    const fsmState = String(proc.fsm_state || 'OFFLINE');
    const connected = Boolean(proc.connected);
    if (connBadge) {
      connBadge.textContent = connected ? `FSM 연결됨 (v${proc.station_version || 0})` : 'FSM 오프라인';
      connBadge.style.color = connected ? 'var(--ok)' : 'var(--dim)';
    }
    if (fsmBadge) {
      fsmBadge.textContent = fsmState;
      fsmBadge.className = `proc-badge ${FSM_BADGE_CLASS[fsmState] || 'idle'}`;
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

    // safe_home_ok === false while IDLE
    const safeHomeOk = s?.operation?.safe_home_ok !== false;
    if (homeWarn) {
      homeWarn.hidden = !(connected && fsmState === 'IDLE' && !safeHomeOk);
    }

    // WAITING_PICKUP card
    if (pickupCard) {
      const isPickup = connected && fsmState === 'WAITING_PICKUP';
      pickupCard.hidden = !isPickup;
      if (pickupOrderEl) pickupOrderEl.textContent = proc.active_order_id ? `주문: ${proc.active_order_id}` : '';
    }

    if (pauseActiveBtn) {
      pauseActiveBtn.disabled = !(connected && fsmState === 'RUNNING');
    }

    renderDiscard(proc);
    renderInterrupted(proc, s);
    renderOrders(proc);
  }

  return { update };
}
