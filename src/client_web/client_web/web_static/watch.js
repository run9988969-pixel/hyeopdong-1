// Read-only spectator dashboard script subscribing to /api/watch/stream (SSE).
import {createWatch3D} from '/watch3d.js';

const params = new URLSearchParams(window.location.search);
const trackedOrderId = (params.get('order') || '').trim();

const sseBadge = document.getElementById('sse-badge');
const fsmBadge = document.getElementById('fsm-badge');
const cellStateEl = document.getElementById('cell-state');
const substepEl = document.getElementById('substep-line');
const progressTextEl = document.getElementById('progress-text');
const progressBarEl = document.getElementById('progress-bar');
const activeOrderEl = document.getElementById('active-order-line');
const queuePosEl = document.getElementById('queue-pos');
const trackedOrderEl = document.getElementById('tracked-order-line');
const ordersTbody = document.getElementById('orders-tbody');
const jointEls = Array.from(document.querySelectorAll('[data-j]'));

function escapeHtml(text) {
  return String(text ?? '')
    .replaceAll('&', '&amp;')
    .replaceAll('<', '&lt;')
    .replaceAll('>', '&gt;')
    .replaceAll('"', '&quot;');
}

function renderSnapshot(snap) {
  if (!snap || typeof snap !== 'object') return;

  if (snap.fsm_connected) {
    fsmBadge.textContent = '셀 연결됨';
    fsmBadge.className = 'badge ok';
  } else {
    fsmBadge.textContent = '셀 미연결';
    fsmBadge.className = 'badge err';
  }

  const cellState = snap.cell_state || snap.packml_state || snap.fsm_state || 'UNKNOWN';
  cellStateEl.textContent = cellState;
  const substep = snap.substep ? `${snap.substep}` : '대기 중';
  const blockPart = snap.active_block_id ? ` · 블록 ${snap.active_block_id}` : '';
  substepEl.textContent = `세부 단계: ${substep}${blockPart}`;

  const completed = Number(snap.completed_blocks || 0);
  const total = Number(snap.total_blocks || 0);
  const pct = total > 0 ? Math.min(100, Math.round((completed / total) * 100)) : 0;
  progressTextEl.textContent = `${completed} / ${total} (${pct}%)`;
  progressBarEl.style.width = `${pct}%`;
  activeOrderEl.textContent = snap.active_order_id
    ? `진행 중 주문: ${snap.active_order_id}`
    : '진행 중 주문: 없음';

  const joints = Array.isArray(snap.joint_deg) ? snap.joint_deg : [0, 0, 0, 0, 0, 0];
  jointEls.forEach((el, idx) => {
    const val = Number(joints[idx] ?? 0);
    el.textContent = `${val.toFixed(1)}°`;
  });

  const orders = Array.isArray(snap.orders) ? snap.orders : [];
  if (trackedOrderId) {
    trackedOrderEl.textContent = `추적 주문: ${trackedOrderId}`;
    const idx = orders.findIndex((o) => o && o.order_id === trackedOrderId);
    if (snap.active_order_id === trackedOrderId) {
      queuePosEl.textContent = '진행 중';
    } else if (idx >= 0) {
      const pos = orders[idx].queue_position ?? idx;
      queuePosEl.textContent = pos === 0 ? '진행 중' : `${pos}번 대기`;
    } else {
      queuePosEl.textContent = '대기열 없음';
    }
  } else {
    trackedOrderEl.textContent = `총 대기 주문: ${snap.queued_count ?? orders.length}건`;
    queuePosEl.textContent = `${snap.queued_count ?? orders.length}건`;
  }

  if (orders.length === 0) {
    ordersTbody.innerHTML = '<tr><td colspan="4" class="empty">접수된 주문이 없습니다.</td></tr>';
  } else {
    ordersTbody.innerHTML = orders
      .map((o, idx) => {
        const oid = escapeHtml(o.order_id);
        const pos = o.queue_position ?? idx;
        const status = escapeHtml(o.status || 'QUEUED');
        const c = Number(o.completed_blocks ?? 0);
        const t = Number(o.total_blocks ?? 0);
        const hl = trackedOrderId && o.order_id === trackedOrderId ? ' class="highlight"' : '';
        return `<tr${hl}><td>${pos}</td><td>${oid}</td><td>${status}</td><td>${c} / ${t}</td></tr>`;
      })
      .join('');
  }
}

// ---- 3D 화면 ----
const SOURCE_TEXT = {
  service: '블록 정보: FSM 에서 받음 (전체)',
  fallback: '블록 정보: 진행 기록으로 표시 (이 페이지 서버가 켜진 뒤 블록만)',
  none: '블록 정보: 진행 중인 주문 없음',
};
const sceneSourceEl = document.getElementById('scene-source');
const noteEl = document.getElementById('view3d-note');
let w3d = null;
let pendingScene = null;
let pendingSnap = null;

createWatch3D(document.getElementById('view3d'), {
  onInfo: (info) => {
    noteEl.textContent = info.mesh ? '' : '간단한 로봇 모양으로 표시 중 (로봇 메쉬 없음)';
  },
}).then((api) => {
  w3d = api;
  if (params.get('debug') === '1') window.__w3d = api;
  const viewsEl = document.getElementById('view3d-views');
  for (const n of api.views) {
    const b = document.createElement('button');
    b.type = 'button';
    b.textContent = n;
    b.onclick = () => api.view(n);
    viewsEl.append(b);
  }
  const toggle = (id, fn) => {
    const b = document.getElementById(id);
    b.onclick = () => {
      const on = b.getAttribute('aria-pressed') !== 'true';
      b.setAttribute('aria-pressed', String(on));
      fn(on);
    };
  };
  toggle('toggle-ghost', (on) => api.setGhost(on));
  toggle('toggle-robot', (on) => api.setRobotVisible(on));
  if (pendingScene) api.setScene(pendingScene);
  if (pendingSnap) api.setSnapshot(pendingSnap);
}).catch((err) => {
  noteEl.textContent = `3D 화면을 열 수 없어요: ${err?.message || err}`;
});

function renderScene(sc) {
  const STATUS_TEXT = {ABORTED: '중단된 주문', PAUSED: '일시정지된 주문', WAITING_PICKUP: '완성품 대기 주문'};
  const st = STATUS_TEXT[sc?.order_status];
  sceneSourceEl.textContent = (SOURCE_TEXT[sc?.source] || SOURCE_TEXT.none) +
    (st && sc?.source !== 'none' ? ` · ${st} (${sc.order_id}) 의 판 위 블록` : '');
  if (w3d) w3d.setScene(sc);
  else pendingScene = sc;
}

function connectStream() {
  const es = new EventSource('/api/watch/stream');
  es.addEventListener('open', () => {
    sseBadge.textContent = '실시간 연결됨';
    sseBadge.className = 'badge ok';
  });
  es.addEventListener('snapshot', (ev) => {
    try {
      const data = JSON.parse(ev.data);
      renderSnapshot(data);
      if (w3d) w3d.setSnapshot(data);
      else pendingSnap = data;
    } catch {
      // Ignore malformed frames
    }
  });
  es.addEventListener('scene', (ev) => {
    try {
      renderScene(JSON.parse(ev.data));
    } catch {
      // Ignore malformed frames
    }
  });
  es.addEventListener('error', () => {
    sseBadge.textContent = '재연결 중...';
    sseBadge.className = 'badge warn';
  });
}

connectStream();
