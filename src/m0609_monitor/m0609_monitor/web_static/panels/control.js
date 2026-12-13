// 웹 HMI 쓰기 채널(ControlClient 역할): PIN 잠금 해제, 단일 제어권, E-STOP 관리.
const $ = id => document.getElementById(id);

export function initControl({ onStatusChange, onNote }) {
  let token = sessionStorage.getItem('m0609_ctrl_token') || '';
  let me = { control_enabled: false, has_control: false, is_local: false, demo: false, owner: null };
  let serverOwner = null;
  let acquiredAt = 0;

  const lockBtn = $('ctrl-lock');
  const estopBtn = $('estop');
  const resumeBtn = $('demo-resume');

  function headers(extra = {}) {
    const h = { 'X-Monitor': '1', ...extra };
    if (token) h['X-Control-Token'] = token;
    return h;
  }

  function hasControl() {
    return Boolean(me.control_enabled && me.has_control);
  }

  function render() {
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
      lockBtn.textContent = `● 제어 중 (${me.owner || '나'}) · 반납`;
      lockBtn.className = 'ctrl-active';
      lockBtn.title = '클릭하면 제어권을 반납합니다';
    } else if (serverOwner) {
      lockBtn.textContent = `🔒 ${serverOwner} 제어 중 · 인수`;
      lockBtn.className = 'ctrl-busy';
      lockBtn.title = 'PIN 입력 후 제어권을 인수할 수 있습니다';
    } else {
      lockBtn.textContent = '🔓 제어 잠금 해제';
      lockBtn.className = '';
      lockBtn.title = me.is_local ? '로컬 PC는 빈 PIN으로도 잠금 해제 가능' : 'PIN을 입력해 제어권 획득';
    }

    const canEstop = me.has_control || me.is_local;
    estopBtn.disabled = !canEstop;
    estopBtn.title = canEstop ? '클릭 즉시 비상/안전 정지 (DR_SSTOP)' : '제어 잠금 해제 후 E-STOP 가능';
    resumeBtn.hidden = !(me.demo && canEstop);
    onStatusChange?.(hasControl());
  }

  async function refreshMe() {
    try {
      const r = await fetch('/api/me', { headers: token ? { 'X-Control-Token': token } : {} });
      if (!r.ok) return;
      me = await r.json();
      if (!me.has_control && token) {
        token = '';
        sessionStorage.removeItem('m0609_ctrl_token');
      }
      serverOwner = me.owner;
      render();
    } catch {
      // ignore transient network errors
    }
  }

  async function acquire(force = false, pinOverride = null, opOverride = null) {
    let pin = pinOverride;
    if (pin === null) {
      const hint = me.is_local
        ? '제어 PIN을 입력하세요 (로컬 PC는 빈 칸 후 확인 가능):'
        : '제어 PIN을 입력하세요 (서버 터미널에 출력된 4자리):';
      pin = window.prompt(hint, '');
      if (pin === null) return;
    }
    let op = opOverride;
    if (op === null) {
      const savedOp = localStorage.getItem('m0609_operator') || (me.is_local ? 'local' : 'operator');
      op = window.prompt('작업자 이름(표시용):', savedOp);
      if (op === null) return;
      op = op.trim() || 'operator';
      localStorage.setItem('m0609_operator', op);
    }

    try {
      const r = await fetch('/api/control/acquire', {
        method: 'POST',
        headers: headers({ 'Content-Type': 'application/json' }),
        body: JSON.stringify({ pin, operator: op, force }),
      });
      const data = await r.json();
      if (r.status === 409) {
        if (window.confirm(`${data.message}\n제어권을 강제로 인수하시겠습니까?`)) {
          return acquire(true, pin, op);
        }
        return;
      }
      if (!r.ok || !data.ok) {
        onNote?.(data.message || data.error || '제어권 획득 실패', true);
        return;
      }
      token = data.token;
      acquiredAt = performance.now();
      sessionStorage.setItem('m0609_ctrl_token', token);
      me.control_enabled = true;
      me.has_control = true;
      me.owner = data.owner;
      serverOwner = data.owner;
      render();
      onNote?.(data.message || '제어권 획득 완료', false);
    } catch (e) {
      onNote?.(`제어권 요청 오류: ${e}`, true);
    }
  }

  async function release() {
    try {
      await fetch('/api/control/release', { method: 'POST', headers: headers() });
    } catch {
      // ignore
    }
    token = '';
    sessionStorage.removeItem('m0609_ctrl_token');
    me.has_control = false;
    serverOwner = null;
    render();
    onNote?.('제어권을 반납했습니다 (보기 전용)', false);
  }

  lockBtn.onclick = () => {
    if (me.has_control) release();
    else acquire(false);
  };

  estopBtn.onclick = async () => {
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
    const prevEnabled = me.control_enabled;
    me.control_enabled = Boolean(s.control.enabled);
    serverOwner = s.control.owner;
    const inGrace = performance.now() - acquiredAt < 1500;
    if (me.has_control && !inGrace && (!s.control.locked || (me.owner && serverOwner !== me.owner))) {
      // 다른 작업자가 제어권을 인수했거나 서버가 재시작됨
      me.has_control = false;
      token = '';
      sessionStorage.removeItem('m0609_ctrl_token');
      onNote?.(serverOwner ? `제어권이 ${serverOwner}(으)로 넘어갔습니다` : '제어권이 해제되었습니다', true);
    }
    if (prevEnabled !== me.control_enabled || render._owner !== serverOwner || render._has !== me.has_control) {
      render._owner = serverOwner;
      render._has = me.has_control;
      render();
    }
  }

  return { refreshMe, update, headers, hasControl };
}
