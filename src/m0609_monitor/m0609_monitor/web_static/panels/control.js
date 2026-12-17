// 웹 HMI 쓰기 채널(ControlClient): 우선순위 제어권(seq 동기화), PIN/역할 모달, E-STOP 관리.
const $ = id => document.getElementById(id);

export function initControl({ onStatusChange, onTokenChange, onEstop, onNote }) {
  let token = sessionStorage.getItem('m0609_ctrl_token') || '';
  let me = {
    control_enabled: false, has_control: false, is_local: false,
    demo: false, owner: null, role: null, seq: 0, hints: {},
  };
  let serverOwner = null;
  let serverRole = null;
  let lastSeq = -1;
  let recActive = false; // v3 S5: 기록 진행 여부 (app.js refreshRec → setRecActive)

  const lockBtn = $('ctrl-lock');
  const estopBtn = $('estop');
  const resumeBtn = $('demo-resume');
  const recBtn = $('rec');
  const memoIn = $('memo');

  // 다크모드 PIN / 역할 모달 요소
  const modal = $('auth-modal');
  const form = $('auth-form');
  const roleSel = $('auth-role');
  const nameIn = $('auth-name');
  const pinIn = $('auth-pin');
  const forceWrap = $('auth-force-wrap');
  const forceChk = $('auth-force');
  const errEl = $('auth-err');
  const hintBox = $('auth-hints');
  const cancelBtn = $('auth-cancel');

  function headers(extra = {}) {
    const h = { 'X-Monitor': '1', ...extra };
    if (token) h['X-Control-Token'] = token;
    return h;
  }

  function hasControl() {
    return Boolean(me.control_enabled && me.has_control);
  }

  // v3 S5 (Step 1 경량 편의): 모달에서 획득한 PIN을 sessionStorage에 캐시해
  // 공정 탭 #proc-pin(주문 시작·기록 X-Pin 폴백)에 자동 채운다.
  // 탭 단위 저장·닫으면 소거. SessionManager 이중 토큰 분리는 Step 2 보류.
  function autofillProcPin() {
    const cached = sessionStorage.getItem('m0609_pin_cache') || '';
    const procPin = $('proc-pin');
    if (procPin && cached && !procPin.value.trim()) procPin.value = cached;
  }

  function render() {
    // v3 S5: 기록 중에는 #rec 상시 노출 — 원격 작업자도 X-Pin으로 기록 정지·메모 가능
    const canRec = me.is_local || hasControl() || recActive;
    recBtn.hidden = !canRec;
    if (memoIn) memoIn.hidden = !canRec;
    if (!me.control_enabled) {
      lockBtn.textContent = '🔒 보기 전용';
      lockBtn.disabled = true;
      lockBtn.className = '';
      lockBtn.title = '--enable-control 옵션으로 실행 시 제어 활성화';
      estopBtn.disabled = true;
      estopBtn.title = '읽기 전용 모드 (--enable-control 필요)';
      resumeBtn.hidden = true;
      onStatusChange?.(false);
      return;
    }

    lockBtn.disabled = false;
    if (me.has_control) {
      const rtag = me.role === 'admin' ? '관리자' : '작업자';
      lockBtn.textContent = `● 제어 중 (${me.owner || '나'}·${rtag}) · 반납`;
      lockBtn.className = 'ctrl-active';
      lockBtn.title = '클릭하면 제어권을 반납합니다';
    } else if (serverOwner) {
      const rtag = serverRole === 'admin' ? '관리자' : '작업자';
      lockBtn.textContent = `🔒 ${serverOwner}(${rtag}) 제어 중`;
      lockBtn.className = 'ctrl-busy';
      lockBtn.title = '다른 사용자가 제어 중입니다 (관리자 비상 회수 가능)';
    } else {
      lockBtn.textContent = '🔓 제어권 획득';
      lockBtn.className = '';
      lockBtn.title = 'PIN과 역할을 선택해 제어권을 획득합니다';
    }

    // v3 S1 (ISO 13850): E-STOP은 제어권(lease)과 무관하게 상시 가능 — 읽기 전용 모드(!control_enabled)에서만 비활성.
    estopBtn.disabled = !me.control_enabled;
    estopBtn.title = me.control_enabled ? '클릭 즉시 급정지 (DR_QSTOP, 연타해도 정지만 수행)' : '제어 기능 활성화 후 E-STOP 가능';
    const canEstop = me.has_control || me.is_local;  // resumeBtn(demo)은 기존 lease/local 게이팅 유지
    resumeBtn.hidden = !(me.demo && canEstop);
    onStatusChange?.(hasControl());
  }

  function renderHints() {
    const h = me.hints || {};
    const lines = [];
    if (h.operator_hint) lines.push(h.operator_hint);
    if (h.admin_hint) lines.push(h.admin_hint);
    if (me.is_local && h.local_hint) lines.push(h.local_hint);
    hintBox.replaceChildren(...lines.map(t => {
      const p = document.createElement('div');
      p.textContent = '• ' + t;
      return p;
    }));
  }

  function updateForceVisibility() {
    const busy = Boolean(serverOwner && !me.has_control);
    const isAdmin = roleSel.value === 'admin';
    forceWrap.hidden = !(busy && isAdmin);
    if (forceWrap.hidden) forceChk.checked = false;
  }

  function openModal() {
    errEl.textContent = '';
    const savedOp = localStorage.getItem('m0609_operator') || (me.is_local ? 'local' : 'operator');
    nameIn.value = savedOp;
    pinIn.value = '';
    roleSel.value = (serverOwner && !me.has_control) ? 'admin' : 'operator';
    renderHints();
    updateForceVisibility();
    modal.hidden = false;
    pinIn.focus();
  }

  function closeModal() {
    modal.hidden = true;
    errEl.textContent = '';
  }

  let downOnBackdrop = false;
  roleSel.onchange = updateForceVisibility;
  cancelBtn.onclick = closeModal;
  modal.onmousedown = e => { downOnBackdrop = (e.target === modal); };
  modal.onclick = e => {
    if (downOnBackdrop && e.target === modal) closeModal();
    downOnBackdrop = false;
  };

  form.onsubmit = async e => {
    e.preventDefault();
    errEl.textContent = '';
    const role = roleSel.value;
    const op = nameIn.value.trim() || role;
    const pin = pinIn.value.trim();
    const force = Boolean(role === 'admin' && forceChk.checked);
    localStorage.setItem('m0609_operator', op);

    try {
      const r = await fetch('/api/control/acquire', {
        method: 'POST',
        headers: headers({ 'Content-Type': 'application/json' }),
        body: JSON.stringify({ pin, operator: op, role, force }),
      });
      const data = await r.json();
      if (!r.ok || !data.ok) {
        errEl.textContent = data.message || data.error || '제어권 획득 실패';
        if (r.status === 409 && role === 'admin') {
          forceWrap.hidden = false;
          forceChk.checked = true;
        }
        return;
      }
      token = data.token;
      sessionStorage.setItem('m0609_ctrl_token', token);
      // v3 S5: 획득에 성공한 PIN만 캐시 (실패 PIN은 캐시하지 않음) → #proc-pin 자동 채움
      if (pin) sessionStorage.setItem('m0609_pin_cache', pin);
      autofillProcPin();
      onTokenChange?.(token);
      me.control_enabled = true;
      me.has_control = true;
      me.owner = data.owner;
      me.role = data.role;
      serverOwner = data.owner;
      serverRole = data.role;
      if (typeof data.seq === 'number') lastSeq = Math.max(lastSeq, data.seq);
      closeModal();
      render();
      onNote?.(data.message || '제어권 획득 완료', false);
    } catch (err) {
      errEl.textContent = `통신 오류: ${err}`;
    }
  };

  async function refreshMe() {
    try {
      const r = await fetch('/api/me', { headers: token ? { 'X-Control-Token': token } : {} });
      if (!r.ok) return;
      me = await r.json();
      if (!me.has_control && token) {
        token = '';
        sessionStorage.removeItem('m0609_ctrl_token');
        onTokenChange?.('');
      }
      serverOwner = me.owner;
      serverRole = me.role;
      if (typeof me.seq === 'number') lastSeq = Math.max(lastSeq, me.seq);
      render();
    } catch {
      // ignore transient network errors
    }
  }

  async function release() {
    try {
      const r = await fetch('/api/control/release', { method: 'POST', headers: headers() });
      const data = await r.json().catch(() => ({}));
      if (typeof data.seq === 'number') lastSeq = Math.max(lastSeq, data.seq);
    } catch {
      // ignore
    }
    token = '';
    sessionStorage.removeItem('m0609_ctrl_token');
    onTokenChange?.('');
    me.has_control = false;
    me.role = null;
    serverOwner = null;
    serverRole = null;
    render();
    onNote?.('제어권을 반납했습니다 (보기 전용)', false);
  }

  lockBtn.onclick = () => {
    if (me.has_control) release();
    else openModal();
  };

  estopBtn.onclick = async () => {
    onEstop?.();
    onNote?.('E-STOP 전송 중...', true);
    try {
      const r = await fetch('/api/estop', { method: 'POST', headers: headers() });
      const data = await r.json();
      onNote?.(data.message || data.error || (r.ok ? 'E-STOP 완료' : 'E-STOP 거부됨'), !r.ok);
    } catch (e) {
      onNote?.(`E-STOP 통신 오류: ${e}`, true);
    }
  };

  resumeBtn.onclick = async () => {
    try {
      const r = await fetch('/api/demo/resume', { method: 'POST', headers: headers() });
      const data = await r.json();
      onNote?.(data.message || data.error || '데모 재개', !r.ok);
    } catch (e) {
      onNote?.(`데모 재개 오류: ${e}`, true);
    }
  };

  function update(s) {
    if (!s.control) return;
    const seq = typeof s.control.seq === 'number' ? s.control.seq : 0;
    // seq가 과거 번호면 지연 도착한 옛날 SSE 패킷이므로 무시!
    if (seq < lastSeq) return;
    const prevEnabled = me.control_enabled;
    const prevOwner = serverOwner;
    const prevHas = me.has_control;
    lastSeq = seq;
    me.control_enabled = Boolean(s.control.enabled);
    serverOwner = s.control.owner;
    serverRole = s.control.role || null;

    if (me.has_control && (!s.control.locked || (me.owner && serverOwner !== me.owner))) {
      me.has_control = false;
      me.role = null;
      token = '';
      sessionStorage.removeItem('m0609_ctrl_token');
      onTokenChange?.('');
      onNote?.(serverOwner ? `제어권이 ${serverOwner}(으)로 회수되었습니다` : '제어권이 만료/해제되었습니다', true);
    }
    if (prevEnabled !== me.control_enabled || prevOwner !== serverOwner || prevHas !== me.has_control) {
      render();
    }
  }

  // 브라우저 창이 열려 있는 동안 15초마다 Heartbeat로 제어권 자동 연장 (창을 닫으면 5분 후 자동 반납)
  async function sendHeartbeat() {
    if (!hasControl() || !token) return;
    try {
      const r = await fetch('/api/control/heartbeat', { method: 'POST', headers: headers() });
      if (r.status === 403) await refreshMe();
    } catch {
      // 일시적 통신 끊김은 다음 주기에 재시도
    }
  }
  setInterval(sendHeartbeat, 15000);
  document.addEventListener('visibilitychange', () => {
    if (document.visibilityState === 'visible') sendHeartbeat();
  });

  // v3 S2 TOCTOU lease 복구: /api/process/start 응답의 lease_restored=true 수신 시
  // 토큰·소유자·역할·lastSeq·sessionStorage·EventSource(onTokenChange→reconnectStream)를 원자적으로 복원.
  function setToken(data) {
    if (!data || !data.token) return;
    token = data.token;
    sessionStorage.setItem('m0609_ctrl_token', token);
    me.control_enabled = true;
    me.has_control = true;
    if (data.owner) { me.owner = data.owner; serverOwner = data.owner; }
    if (data.role) { me.role = data.role; serverRole = data.role; }
    if (typeof data.seq === 'number') lastSeq = Math.max(lastSeq, data.seq);
    onTokenChange?.(token);
    render();
    onNote?.(data.message || '제어권을 복구했습니다 (공정 시작 실패 → 자동 반납 복구)', false);
  }

  // v3 S5: 기록 상태 알림 (app.js refreshRec) — 기록 중 #rec 상시 노출 게이팅에 사용
  function setRecActive(on) {
    const next = Boolean(on);
    if (next === recActive) return;
    recActive = next;
    render();
  }

  autofillProcPin(); // 초기 로드 시 캐시된 PIN이 있으면 #proc-pin 채움
  return { refreshMe, update, headers, hasControl, getToken: () => token, setToken, setRecActive };
}
