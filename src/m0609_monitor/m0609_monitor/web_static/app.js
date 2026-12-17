// 웹 HMI 메인 진입점: 고정 3D + 상시 통합 로그 + 2탭(모니터링 / 수동 제어·티칭) 연결.
import {initControl} from '/panels/control.js';
import {initManual} from '/panels/manual.js';
import {initProcess} from '/panels/process.js';
import {getCellState} from '/panels/status_model.js';

const $ = id => document.getElementById(id);
const C = {ok: '#5fd376', warn: '#e0a020', stop: '#ff7374', unknown: '#e0a020', lost: '#97a1a7', info: '#9cc7ff',
  real: '#ffb27a', blue: '#338ced', pink: '#e24d8b', grey: '#6b747b', low: '#d28e05'};
const ICON = {ok: '●', warn: '▲', stop: '■', unknown: '▲', lost: '○'};
const LOG = {info: ['●', '#7d888f'], warn: ['▲', C.warn], err: ['■', C.stop]};
const SILENT_MS = 2000, SPAN = 30;

function el(tag, text = '', cls = '') {
  const e = document.createElement(tag);
  e.textContent = text;
  if (cls) e.className = cls;
  return e;
}
const fix = (v, n = 1) => (Number(v.toFixed(n)) + 0).toFixed(n);
const text = (id, t) => { if ($(id).textContent !== t) $(id).textContent = t; };

// ---- 탭 전환 ---------------------------------------------------------------
let activeTab = 'monitor';
let lastBannerJump = false;
const tabBtns = Array.from(document.querySelectorAll('[data-tab-btn]'));
const tabPanes = Array.from(document.querySelectorAll('[data-tab-pane]'));

function setBanner(msg, cls = '', canJump = false) {
  lastBannerJump = Boolean(canJump);
  text('banner-text', msg);
  $('banner').className = cls;
  const jumpBtn = $('banner-goto-manual');
  if (jumpBtn) jumpBtn.hidden = !(lastBannerJump && msg && activeTab !== 'manual');
}

function setSceneStatus(level, pillText) {
  const sc = $('scene');
  if (sc) sc.className = `lv-${level}`;
  const pill = $('scene-status-pill');
  if (pill) {
    pill.textContent = pillText;
    pill.className = `scene-pill ${level}`;
  }
}

function switchTab(name) {
  activeTab = name;
  for (const b of tabBtns) {
    const on = b.dataset.tabBtn === name;
    b.classList.toggle('active', on);
    b.setAttribute('aria-selected', String(on));
  }
  for (const p of tabPanes) {
    p.hidden = p.dataset.tabPane !== name;
  }
  const jumpBtn = $('banner-goto-manual');
  if (jumpBtn) jumpBtn.hidden = !(lastBannerJump && $('banner-text')?.textContent && name !== 'manual');
  if (name === 'monitor' && last && model) {
    drawChart(last.t, model.warn_force);
  } else if (name === 'diag' && last) {
    drawRttChart(last.comm?.rtt_history || []);
  }
}
for (const b of tabBtns) b.onclick = () => switchTab(b.dataset.tabBtn);
if ($('banner-goto-manual')) $('banner-goto-manual').onclick = () => switchTab('manual');
if ($('teach-goto-manual')) $('teach-goto-manual').onclick = () => switchTab('manual');

// ---- 부품 -----------------------------------------------------------------
function rows(id, names, centered) {
  return names.map(n => {
    const track = el('div', '', centered ? 'track c' : 'track'), fill = el('i'), out = el('output', '–');
    track.append(fill);
    $(id).append(el('span', n), track, out);
    return (v, label, color) => {
      const x = Math.max(centered ? -1 : 0, Math.min(1, v));
      fill.style.left = centered ? `${50 + Math.min(0, x) * 50}%` : '0';
      fill.style.width = `${Math.abs(x) * (centered ? 50 : 100)}%`;
      fill.style.background = color;
      out.textContent = label;
    };
  });
}

const head = {};
for (const [k, label] of [['ns', '네임스페이스'], ['link', '연결'], ['target', '대상'], ['robot', '로봇'], ['fsm', '공정'], ['mode', '모드'], ['speed', '운전 속도']]) {
  const box = el('div');
  head[k] = el('dd', '–');
  head[k].id = `head-${k}`;
  box.append(el('dt', label), head[k]);
  $('head').append(box);
}
const tcpCells = {};
for (const [a, b] of [['X', 'A'], ['Y', 'B'], ['Z', 'C']])
  for (const [n, unit] of [[a, 'mm'], [b, '°']]) {
    const v = el('b', '–');
    tcpCells[n] = t => { v.textContent = t === null ? '–' : `${t} ${unit}`; };
    $('tcp').append(el('span', n), v);
  }
const AXES = [['Fx', 'N', 50], ['Fy', 'N', 50], ['Fz', 'N', 50], ['Mx', 'Nm', 10], ['My', 'Nm', 10], ['Mz', 'Nm', 10]];
const DIRS = ['+X', '-X', '+Y', '-Y', '+Z', '-Z'], J = [1, 2, 3, 4, 5, 6].map(i => 'J' + i);
const forceRows = rows('force', AXES.map(a => a[0]), true), reachRows = rows('reach', DIRS, false);
const jointRows = rows('joints', J, true), torqueRows = rows('torque', J, true);

// ---- 외력 그래프 ------------------------------------------------------------
let hist = [];
function addForce(s) {
  if (!s.connected || !s.force_fresh) return;
  const t = s.t - s.force_age, lastP = hist[hist.length - 1];
  if (lastP && t < lastP[0] - 1) hist = [];
  else if (lastP && t - lastP[0] < 0.02) return;
  hist.push([t, s.force_mag]);
  while (hist.length && s.t - hist[0][0] > SPAN + 1) hist.shift();
}
function drawChart(now, limit) {
  const c = $('chart'), k = devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight;
  if (!W) return;
  if (c.width !== Math.round(W * k) || c.height !== Math.round(H * k)) { c.width = Math.round(W * k); c.height = Math.round(H * k); }
  const g = c.getContext('2d'), L = 34, R = W - 8, T = 8, B = H - 20;
  g.setTransform(k, 0, 0, k, 0, 0);
  g.clearRect(0, 0, W, H);
  const m = Math.max(20, limit * 1.3, ...hist.map(p => p[1]));
  const step = [5, 10, 20, 50, 100, 200, 500].find(s => m <= s * 4) || 1000, top = Math.ceil(m / step) * step;
  const X = t => R - (now - t) / SPAN * (R - L), Y = v => B - v / top * (B - T);
  g.font = '12px sans-serif';
  g.lineWidth = 1;
  g.textBaseline = 'middle';
  for (let v = 0; v <= top; v += step) {
    g.strokeStyle = '#33393d';
    g.beginPath(); g.moveTo(L, Y(v)); g.lineTo(R, Y(v)); g.stroke();
    g.fillStyle = '#97a1a7'; g.textAlign = 'right'; g.fillText(v, L - 6, Y(v));
  }
  g.textAlign = 'left'; g.fillText(`${SPAN}초 전`, L, H - 8);
  g.textAlign = 'right'; g.fillText('현재', R, H - 8);
  g.strokeStyle = '#eb6263'; g.setLineDash([6, 4]);
  g.beginPath(); g.moveTo(L, Y(limit)); g.lineTo(R, Y(limit)); g.stroke();
  g.setLineDash([]);
  g.fillStyle = '#f0a3a3'; g.textAlign = 'left'; g.fillText(`경고 기준 ${limit} N`, L + 6, Y(limit) - 9);
  g.save();
  g.beginPath(); g.rect(L, 0, R - L, H); g.clip();
  g.strokeStyle = C.pink; g.lineWidth = 2; g.lineJoin = 'round';
  g.beginPath();
  hist.forEach(([t, v], i) => i && t - hist[i - 1][0] < 1 ? g.lineTo(X(t), Y(v)) : g.moveTo(X(t), Y(v)));
  g.stroke();
  g.restore();
}

// ---- 화면 갱신 --------------------------------------------------------------
let model = null, scene = null, last = null, lastAt = 0, recOn = false;
let manualPanel = null;
let liveLogFilter = 'all';
let liveLogChannel = 'all';
const fsmLogHistory = [];
let lastFsmLogSig = '';
let toastTimer = null;
const showNote = (msg, isErr) => {
  const elNote = $('toast-note') || $('rec-note');
  if (!elNote) return;
  elNote.textContent = msg || '';
  elNote.className = isErr ? 'err' : '';
  if (toastTimer) clearTimeout(toastTimer);
  if (msg && elNote.id === 'toast-note') {
    toastTimer = setTimeout(() => { elNote.textContent = ''; elNote.className = ''; }, 6000);
  }
};

const logChBtns = Array.from(document.querySelectorAll('[data-log-ch]'));
for (const b of logChBtns) {
  b.onclick = () => {
    liveLogChannel = b.dataset.logCh || 'all';
    for (const x of logChBtns) x.setAttribute('aria-pressed', String(x === b));
    if (last) refreshLiveLog(last, true);
  };
}

const logFilterBtns = Array.from(document.querySelectorAll('[data-log-filter]'));
for (const b of logFilterBtns) {
  b.onclick = () => {
    liveLogFilter = b.dataset.logFilter || 'all';
    for (const x of logFilterBtns) x.setAttribute('aria-pressed', String(x === b));
    if (last) refreshLiveLog(last, true);
  };
}

let reconnectStream = null;
const controlPanel = initControl({
  onStatusChange: canWrite => {
    manualPanel?.setWritable(canWrite);
  },
  onTokenChange: () => reconnectStream?.(),
  onEstop: () => manualPanel?.disarm(),
  onNote: showNote,
});
manualPanel = initManual(controlPanel, {
  onNote: showNote,
  onEstopKey: () => { if (!$('estop').disabled) $('estop').click(); },
  isManualTabActive: () => activeTab === 'manual' || activeTab === 'teach',
});
const processPanel = initProcess({
  switchTab,
  getToken: () => controlPanel.getToken(),
  getPin: () => $('proc-pin')?.value?.trim() || '',
  showNote,
  setToken: (data) => controlPanel.setToken?.(data),
});

function refreshSafety(s) {
  let t = {real: ['실제 로봇', C.real], virtual: ['시뮬레이션', C.info]}[s.connected ? s.system : null]
    || ['확인 안 됨', C.warn];
  if (s.demo) t = ['예시 데이터', C.info];
  else if (!s.connected) t = ['없음', C.lost];
  head.target.style.color = t[1];
  head.target.textContent = t[0];
  head.link.textContent = s.connected ? '정상' : '끊김';
  head.link.style.color = s.connected ? '' : C.stop;
  head.mode.textContent = ['직접교시', 'PC 원격'][s.info.mode] ?? '–';
  head.mode.style.color = s.info.mode === 0 ? C.warn : '';
  head.speed.textContent = ['일반', '감속'][s.info.speed_mode] ?? '–';

  let name = s.state_ko;
  if (s.grade === 'lost') name = '연결 안 됨';
  else if (s.grade === 'unknown') name = s.moving ? '움직이는 중' : '상태 확인 중';

  // 좌측 3D 하단 미니 바 및 최상단 헤더 로봇 상태 갱신
  text('mini-state', `${ICON[s.grade]} ${name}`);
  $('mini-state').style.color = C[s.grade];
  head.robot.textContent = `${ICON[s.grade]} ${name}`;
  head.robot.style.color = C[s.grade];

  // v3 S4: 서버가 계산한 단일 해석기 출력(cell_state)을 소비 — 구 deriveStatusModel 대체.
  // status.{level,icon,pill} → 3D 뷰어 좌상단 배지, status.{banner,key,can_jump_manual} → 상단 배너.
  const cs = getCellState(s);
  setSceneStatus(cs.status.level, `${cs.status.icon} ${cs.status.pill}`);

  // 정지/알람 이상 시에만 좌측 1줄 멈춤 스냅샷 노출 (평소엔 숨김)
  const p = s.last_stop;
  const snapEl = $('stop-snapshot');
  if (snapEl) {
    const showSnap = s.grade === 'stop' || cs.status.level === 'stop';
    if (showSnap && (p || s.last_alarm)) {
      const parts = [];
      if (p) {
        if (p.force !== null && p.force !== undefined) parts.push(`외력 ${p.force} N`);
        if (p.tcp) parts.push(`위치 (${p.tcp[0]}, ${p.tcp[1]}, ${p.tcp[2]}) mm`);
      }
      if (s.last_alarm) parts.push(`${s.last_alarm.clock} ${s.last_alarm.text}`);
      const snapText = parts.length ? `멈춤 스냅샷 · ${parts.join(' · ')}` : '';
      snapEl.hidden = !snapText;
      if (snapText && snapEl.textContent !== snapText) snapEl.textContent = snapText;
    } else {
      snapEl.hidden = true;
    }
  }

  let b = cs.status.banner;
  let cls = cs.status.level === 'stop' ? 'stop' : cs.status.level === 'warn' ? 'warn' : '';
  if (!b && s.grade === 'stop') {
    b = `■ ${s.state_ko}` + (p ? ` (${p.clock})` : '') + ' — 원인 제거 후 [안전정지·서보 리셋] 필요';
    cls = 'stop';
  } else if (cs.status.key === 'disconnected' && s.tcp) {
    b = '○ 로봇과 연결되지 않음, 화면은 마지막으로 받은 값';
  }
  // can_jump_manual(v3 §3.2): 배너 [복구·제어 화면 열기] 점프 버튼 노출 여부 — 구 Boolean(recovery) 대체.
  setBanner(b, cls, Boolean(cs.status.can_jump_manual));
  document.body.classList.toggle('lost', !s.connected);
}

function refreshValues(s) {
  text('speed', `베이스 좌표계, 속도 ${s.speed.toFixed(0)} mm/s`);
  'XYZ'.split('').forEach((n, i) => tcpCells[n](s.tcp ? fix(s.tcp[12 + i] * 1000) : null));
  'ABC'.split('').forEach((n, i) => tcpCells[n](s.abc ? fix(s.abc[i]) : null));
  text('mini-tcp', s.posx ? `X ${fix(s.posx[0])}  Y ${fix(s.posx[1])}  Z ${fix(s.posx[2])} mm` : '–');
  text('mini-force', s.force_mag != null ? `${s.force_mag.toFixed(1)} N` : '–');

  // 전역 실행 중 명령 / 최근 명령 바 갱신
  const op = s.operation || {};
  const ac = op.active_cmd || null;
  const rc = Array.isArray(op.recent_cmds) && op.recent_cmds.length ? op.recent_cmds[0] : null;
  const fmtCmd = (c) => {
    if (!c) return '';
    const parts = [c.cmd || '?'];
    if (Array.isArray(c.target) && c.target.length >= 3) {
      parts.push(`→ (${Number(c.target[0]).toFixed(1)}, ${Number(c.target[1]).toFixed(1)}, ${Number(c.target[2]).toFixed(1)})`);
    } else if (c.target_z != null) {
      parts.push(`Z≤${Number(c.target_z).toFixed(1)}`);
    }
    if (c.vel != null) parts.push(`${c.vel}mm/s`);
    if (c.push_n != null) parts.push(`${c.push_n}N`);
    return parts.join(' ');
  };
  const cmdBar = $('live-cmd-bar');
  if (cmdBar) {
    if (ac) {
      text('live-cmd-label', '▶ 실행 중');
      text('live-cmd-text', fmtCmd(ac));
      text('live-cmd-meta', `${ac.owner || ''} · ${ac.started_at || ''}`);
      cmdBar.style.borderColor = 'var(--blue)';
    } else if (rc) {
      text('live-cmd-label', rc.ok ? '최근 명령' : '최근 실패');
      text('live-cmd-text', fmtCmd(rc));
      text('live-cmd-meta', `${rc.ok ? 'OK' : 'FAIL'} · ${rc.duration_s != null ? rc.duration_s + 's' : ''} · ${rc.ended_at || ''}`);
      cmdBar.style.borderColor = rc.ok ? '' : 'var(--stop)';
    } else {
      text('live-cmd-label', '명령');
      text('live-cmd-text', '대기 중');
      text('live-cmd-meta', '');
      cmdBar.style.borderColor = '';
    }
  }

  const n = s.info.tcp_name;
  text('tcp-name', !s.connected ? (s.tcp ? '마지막으로 받은 값' : '') : n ? `TCP 설정: ${n}` : n === ''
    ? 'TCP 설정 없음: 플랜지(손목 끝) 기준' : 'TCP 설정 확인 중' + (s.tcp_calibrated ? '' : ': 지금은 플랜지(손목 끝) 기준'));

  const r = s.reach;
  if (r) {
    text('ratio', `${(r.ratio * 100).toFixed(0)}%`);
    text('dist', `팔을 편 정도, 어깨–손목 ${(r.distance * 1000).toFixed(0)} / ${(model.r_max * 1000).toFixed(0)} mm`);
    DIRS.forEach((d, i) => {
      const [m, floor] = r.margins[d], mm = m * 1000, low = mm < model.warn_margin;
      reachRows[i](m / 0.6, (low ? '▲ ' : '') + (mm > 600 ? '600 mm 이상' : `${mm.toFixed(0)} mm${floor ? ' 바닥' : ''}`), low ? C.low : C.blue);
    });
  }

  const fresh = s.connected && s.force_fresh;
  text('fmag', s.force_mag != null ? `${s.force_mag.toFixed(1)} N` : '–');
  $('fmag').style.color = fresh ? '' : C.lost;
  const note = !s.connected ? ['연결 안 됨', C.lost] : (s.force_mag == null && !s.force) ? ['권한 없음 또는 측정 대기', '']
    : !fresh ? [`▲ ${s.force_age.toFixed(0)}초 전 값 (드라이버 응답 대기)`, C.warn]
      : s.system === 'virtual' && !s.demo ? ['시뮬레이션 값이라 실제 외력이 아님', C.info]
        : s.force_mag > model.warn_force ? ['합력 ▲ 경고 기준 초과', C.stop] : ['합력, 경고 기준 이내', ''];
  text('fnote', note[0]);
  $('fnote').style.color = note[1];
  AXES.forEach(([, unit, full], i) => {
    const v = s.force ? s.force[i] : null;
    forceRows[i]((v ?? 0) / full, v === null ? '–' : `${v >= 0.05 ? '+' : ''}${fix(v)} ${unit}`, fresh ? C.pink : C.grey);
  });

  if (s.q.every(v => v !== null)) {
    let best = null;
    s.q.forEach((d, i) => {
      const lim = model.limits[i], left = lim - Math.abs(d), low = left < 10;
      jointRows[i](d / lim, `${low ? '▲' : ''}${fix(d)}° / ±${lim}°`, low ? C.low : C.blue);
      if (!best || left < best[1]) best = [i, left];
    });
    text('jnote', `가장 가까운 한계: J${best[0] + 1}, ${best[1].toFixed(0)}° 남음`);
  }
  J.forEach((_, i) => {
    const t = s.ext_torque ? s.ext_torque[i] : null;
    torqueRows[i]((t ?? 0) / 30, t === null ? '–' : `${fix(t)} Nm`, s.ext_torque_fresh ? C.pink : C.grey);
  });
  text('tnote', !s.ext_torque ? '값 없음' : s.ext_torque_fresh ? '막대 ±30 Nm' : `▲ ${s.ext_torque_age.toFixed(0)}초 전 값`);
}

function refreshNodes(s) {
  text('nnote', s.nodes ? `노드 ${s.nodes}개` : '찾는 중');
  const progs = s.programs || [];
  text('programs', progs.length ? progs.join(', ') : (s.nodes ? '관리자(admin) 로그인 시 표시' : '없음'));
  $('programs').style.color = progs.length ? '' : C.lost;
  const key = JSON.stringify(s.node_events || []);
  if (refreshNodes.key === key) return;
  refreshNodes.key = key;
  $('nevents').replaceChildren(...(s.node_events || []).map(e => { const li = el('li'); li.append(el('time', e.clock), el('span', e.text)); return li; }));
}

function refreshAudit(s) {
  const ul = $('audit-list');
  if (!ul) return;
  const rows = s.audit || [];
  const key = JSON.stringify(rows);
  if (refreshAudit.key === key) return;
  refreshAudit.key = key;
  if (!rows.length) {
    text('audit-note', '관리자(admin) 전용');
    ul.innerHTML = '<li class="audit-empty">관리자 PIN 로그인 시 최근 제어 감사 로그가 표시됩니다.</li>';
    return;
  }
  text('audit-note', `최근 ${rows.length}건`);
  ul.replaceChildren(...rows.map(a => {
    const li = el('li');
    const sym = el('span', a.ok ? '✓' : '✕', a.ok ? 'audit-ok' : 'audit-err');
    li.append(el('time', a.clock || ''), sym, el('span', `[${a.owner || 'sys'}] ${a.action || ''}: ${a.message || ''}`));
    return li;
  }));
}

function refreshRec(r) {
  recOn = r.on;
  controlPanel.setRecActive?.(r.on); // v3 S5: 기록 중 #rec 상시 노출 (원격 작업자 X-Pin 정지/메모)
  const p = n => String(n).padStart(2, '0');
  text('rec', r.on ? `■ 기록 정지 ${p(Math.floor(r.sec / 60))}:${p(r.sec % 60)}` : '● 기록 시작');
  $('rec').classList.toggle('on', r.on);
  if (r.note) {
    text('rec-note', r.note);
    $('rec-note').className = r.error ? 'err' : '';
  }
}

function _clockNow() {
  const d = new Date();
  const p = n => String(n).padStart(2, '0');
  return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
}

function refreshLiveLog(s, force = false) {
  const list = $('live-log');
  if (!list) return;

  // FSM 상태·알림 변화만 경량 히스토리에 적재 (중복 방지)
  const proc = s.process || null;
  if (proc && proc.connected) {
    const fState = String(proc.fsm_state || '');
    const fSub = String(proc.substep || '');
    const fAlert = String(proc.alert || '');
    const fOrd = String(proc.active_order_id || '');
    const sig = `${fState}|${fSub}|${fAlert}|${fOrd}`;
    if (sig !== lastFsmLogSig) {
      lastFsmLogSig = sig;
      const lvl = fState === 'ABORTED' ? 'err' : (fState.startsWith('PAUSED') || fAlert ? 'warn' : 'info');
      const parts = [fState];
      if (fSub) parts.push(fSub);
      if (fOrd) parts.push(fOrd);
      if (fAlert) parts.push(`— ${fAlert}`);
      fsmLogHistory.unshift({ clock: _clockNow(), level: lvl, ch: 'proc', tag: 'FSM', text: parts.join(' ') });
      if (fsmLogHistory.length > 40) fsmLogHistory.length = 40;
    }
  }

  const evs = s.events || [];
  const nevs = s.node_events || [];
  const cmds = (s.operation && Array.isArray(s.operation.recent_cmds)) ? s.operation.recent_cmds : [];

  // 10Hz 전체 JSON.stringify 대신 경량 시그니처로 변경 여부 판별
  const fastSig = [
    liveLogChannel,
    liveLogFilter,
    evs.length, evs[0]?.clock || '', evs[0]?.text || '',
    nevs.length, nevs[0]?.clock || '', nevs[0]?.text || '',
    cmds.length, cmds[0]?.finished_at || cmds[0]?.started_at || '', cmds[0]?.action || '',
    fsmLogHistory.length, fsmLogHistory[0]?.clock || '', fsmLogHistory[0]?.text || '',
  ].join('\x1f');
  if (!force && refreshLiveLog.key === fastSig) return;
  refreshLiveLog.key = fastSig;

  const rows = [];
  if (liveLogChannel === 'all' || liveLogChannel === 'robot') {
    for (const e of evs) {
      rows.push({ clock: e.clock || '', level: e.level || 'info', ch: 'robot', tag: 'SYS', text: e.text || '' });
    }
    for (const n of nevs) {
      rows.push({ clock: n.clock || '', level: 'info', ch: 'robot', tag: 'NODE', text: n.text || '' });
    }
  }
  if (liveLogChannel === 'all' || liveLogChannel === 'cmd') {
    for (const c of cmds) {
      const ok = c.ok !== false;
      // v3 결함수정(결함 6): gateway recent_cmds 키 스키마(cmd/ended_at/target/vel) 정합.
      // 기존 c.action/c.finished_at/c.summary는 gateway가 제공하지 않는 키 → 이름이 항상
      // 'cmd'로 폴백되고 시각이 started_at으로 폴백되던 불일치 수정.
      const clk = String(c.ended_at || c.started_at || '').slice(-8);
      const dur = c.duration_s != null ? ` (${Number(c.duration_s).toFixed(2)}s)` : '';
      const tgt = Array.isArray(c.target) ? ` ${c.target.map(x => Number(x).toFixed(1)).join(',')}` : '';
      const txt = `${c.cmd || 'cmd'}${tgt}${dur}${!ok && c.message ? ' — ' + c.message : ''}`;
      rows.push({ clock: clk, level: ok ? 'info' : 'err', ch: 'cmd', tag: 'CMD', text: txt });
    }
  }
  if (liveLogChannel === 'all' || liveLogChannel === 'proc') {
    for (const f of fsmLogHistory) rows.push(f);
  }

  rows.sort((a, b) => String(b.clock).localeCompare(String(a.clock)));
  const filtered = liveLogFilter === 'all' ? rows : rows.filter(r => r.level === liveLogFilter);
  text('live-log-count', `${filtered.length}건`);
  if (!filtered.length) {
    list.innerHTML = '<li class="audit-empty">표시할 로그가 없습니다.</li>';
    return;
  }
  list.replaceChildren(...filtered.slice(0, 40).map(r => {
    const li = el('li');
    const [sym, col] = LOG[r.level] || LOG.info;
    const badge = el('span', sym);
    badge.style.color = col;
    const tag = el('code', r.tag, 'log-tag');
    li.append(el('time', r.clock), badge, tag, el('span', r.text));
    return li;
  }));
}

function drawRttChart(vals) {
  const c = $('rtt-chart');
  if (!c) return;
  const k = devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight;
  if (!W || !H) return;
  if (c.width !== Math.round(W * k) || c.height !== Math.round(H * k)) { c.width = Math.round(W * k); c.height = Math.round(H * k); }
  const g = c.getContext('2d'), L = 36, R = W - 8, T = 8, B = H - 14;
  g.setTransform(k, 0, 0, k, 0, 0);
  g.clearRect(0, 0, W, H);
  const mx = Math.max(20, ...vals, 10) * 1.25;
  const step = [5, 10, 20, 50, 100, 200].find(s => mx <= s * 3) || 500;
  const top = Math.ceil(mx / step) * step;
  g.font = '11px sans-serif';
  g.textBaseline = 'middle';
  for (let v = 0; v <= top; v += step) {
    const y = B - v / top * (B - T);
    g.strokeStyle = '#2d3338';
    g.beginPath(); g.moveTo(L, y); g.lineTo(R, y); g.stroke();
    g.fillStyle = '#8b959b'; g.textAlign = 'right'; g.fillText(`${v}ms`, L - 4, y);
  }
  if (!vals.length) return;
  g.strokeStyle = C.info;
  g.lineWidth = 2;
  g.lineJoin = 'round';
  g.beginPath();
  const n = Math.max(1, vals.length - 1);
  vals.forEach((v, i) => {
    const x = L + (i / n) * (R - L);
    const y = B - Math.min(v, top) / top * (B - T);
    i ? g.lineTo(x, y) : g.moveTo(x, y);
  });
  g.stroke();
}

function setLed(id, lv) {
  const el = $(id);
  if (el) el.className = `cled ${lv}`;
}

const STREAM_LABELS = [
  ['joint_states', 'joint_states (관절 토픽)'],
  ['robot_state', 'get_robot_state (상태 서비스)'],
  ['tool_force', 'get_tool_force (외력 서비스)'],
  ['ext_torque', 'get_external_torque (토크 서비스)'],
];

function refreshComm(s) {
  const c = s.comm || {};
  const hasDetail = Object.keys(c).length > 0;
  const webOk = true;
  const topicOk = hasDetail ? Boolean(s.connected && (c.joint_hz || 0) > 0) : Boolean(s.connected);
  const drvOk = Boolean(s.connected && s.state_fresh && (c.loss_pct ?? 0) < 20);
  const drvWarn = Boolean(s.connected && (!s.state_fresh || (c.loss_pct ?? 0) >= 20));
  setLed('led-web', webOk ? 'ok' : 'stop');
  setLed('led-drv', drvOk ? 'ok' : drvWarn ? 'warn' : 'stop');
  setLed('led-topic', topicOk ? 'ok' : 'stop');

  const rttTxt = c.rtt_ms == null ? '–' : `${c.rtt_ms.toFixed(1)} ms`;
  const avgTxt = c.rtt_avg_ms == null ? '' : ` (평균 ${c.rtt_avg_ms.toFixed(1)})`;
  const hzTxt = c.joint_hz ? `${c.joint_hz.toFixed(1)} Hz` : (hasDetail ? '0 Hz' : (s.connected ? '수신 중' : '0 Hz'));
  text('comm-mini', hasDetail
    ? `${c.rtt_ms == null ? '–' : c.rtt_ms.toFixed(0) + 'ms'} · ${hzTxt}`
    : (s.connected ? '정상 (상세: 관리자)' : '연결 끊김'));
  text('comm-rtt', rttTxt + avgTxt);
  text('comm-loss', hasDetail ? `${(c.loss_pct ?? 0).toFixed(1)}%` : '–');
  $('comm-loss').style.color = !hasDetail ? C.dim : (c.loss_pct ?? 0) >= 20 ? C.stop : (c.loss_pct ?? 0) > 0 ? C.warn : C.ok;
  text('comm-hz', hzTxt);
  text('comm-disc', hasDetail ? `${c.disconnects ?? 0}회` : '–');
  text('comm-summary', hasDetail
    ? (c.poll_count ? `최근 ${c.poll_count}회 서비스 집계` : '대기 중')
    : '상세 진단은 관리자(admin) PIN 로그인 시 표시');

  const stMap = c.streams || {};
  const sKey = JSON.stringify(stMap);
  if (refreshComm.key !== sKey) {
    refreshComm.key = sKey;
    const box = $('comm-streams');
    if (box) {
      box.replaceChildren(...STREAM_LABELS.map(([k, title]) => {
        const info = stMap[k] || { status: 'lost', age_ms: null };
        const row = el('div', '', 'cstream');
        const stLabel = info.status === 'ok' ? 'OK' : info.status === 'stale' ? 'STALE' : 'LOST';
        const pill = el('span', stLabel, `cpill ${info.status}`);
        const detail = info.hz !== undefined && info.status === 'ok'
          ? `${info.hz.toFixed(1)} Hz`
          : info.age_ms == null ? '수신 없음' : `${Math.round(info.age_ms)} ms 전`;
        row.append(el('span', title), el('code', detail), pill);
        return row;
      }));
    }
  }
  if (activeTab === 'diag') drawRttChart(c.rtt_history || []);
}

function onData(s) {
  last = s;
  lastAt = performance.now();
  text('clock', s.clock);
  refreshSafety(s);
  refreshValues(s);
  if (s.rec) refreshRec(s.rec);
  refreshNodes(s);
  refreshAudit(s);
  refreshComm(s);
  refreshLiveLog(s);
  addForce(s);
  if (activeTab === 'monitor') drawChart(s.t, model.warn_force);
  controlPanel.update(s);
  manualPanel.update(s);
  processPanel.update(s);
  scene?.update(s);
}

function watchdog() {
  if (performance.now() - lastAt < SILENT_MS) return;
  setLed('led-web', 'stop');
  setLed('led-drv', 'stop');
  setLed('led-topic', 'stop');
  text('comm-mini', '연결 끊김');
  setBanner('○ 모니터 서버와 연결 끊김' + (last ? ', 화면은 마지막으로 받은 값' : ''), '', false);
  setSceneStatus('lost', '○ 서버 연결 끊김');
  text('mini-state', `${ICON.lost} 연결 안 됨`);
  $('mini-state').style.color = C.lost;
  head.link.textContent = '끊김';
  head.link.style.color = C.stop;
  document.body.classList.add('lost');
  scene?.update(null);
}

const postRec = async (what, body) => {
  const extra = {'Content-Type': 'application/json'};
  // v3 S5: AUTO 중 원격 작업자도 기록 정지·메모 가능 — 토큰 없을 때 공정 탭 PIN을 X-Pin으로 첨부
  const procPin = $('proc-pin')?.value?.trim() || '';
  if (!controlPanel.getToken() && procPin) extra['X-Pin'] = procPin;
  try {
    const r = await fetch(`/api/record/${what}`, {
      method: 'POST', headers: controlPanel.headers(extra), body: JSON.stringify(body || {}),
    });
    if (!r.ok) {
      const d = await r.json().catch(() => ({}));
      showNote(d.error || `기록 제어 실패 (${r.status}) — 공정 탭 PIN 입력 후 시도하세요`, true);
    }
  } catch (e) {
    showNote(`기록 통신 오류: ${e}`, true);
  }
};
$('rec').onclick = () => recOn ? postRec('stop') : postRec('start', {memo: $('memo').value});
$('memo').onkeydown = e => { if (e.key === 'Enter' && recOn && $('memo').value.trim()) postRec('memo', {memo: $('memo').value}); };

async function start() {
  try {
    model = await (await fetch('/api/model')).json();
  } catch {
    setBanner('○ 모니터 서버와 연결되지 않음', '', false);
    setSceneStatus('lost', '○ 서버 미연결');
    return setTimeout(start, 2000);
  }
  head.ns.textContent = '/' + model.ns;
  controlPanel.refreshMe();
  let activeEs = null;
  let reconnectTimer = null;
  const connect = () => {
    if (reconnectTimer) { clearTimeout(reconnectTimer); reconnectTimer = null; }
    if (activeEs) { activeEs.close(); activeEs = null; }
    const tok = controlPanel.getToken?.() || '';
    const url = tok ? `/api/stream?token=${encodeURIComponent(tok)}` : '/api/stream';
    const es = new EventSource(url);
    activeEs = es;
    es.onmessage = e => onData(JSON.parse(e.data));
    es.onerror = () => {
      es.close();
      if (activeEs === es) {
        activeEs = null;
        reconnectTimer = setTimeout(connect, 1500);
      }
    };
  };
  reconnectStream = connect;
  connect();
  setInterval(watchdog, 500);
  try {
    const {createScene} = await import('/scene.js');
    scene = await createScene(model);
    $('scene-note').hidden = true;
    if (last) scene.update(last);
  } catch (e) {
    console.error(e);
    text('scene-note', '이 브라우저에서는 3D 화면을 볼 수 없습니다. 나머지 값은 정상으로 나옵니다.');
  }
}
start();
